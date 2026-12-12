//! The NVM shadow RAM: word reads through `GLNVM_SRCTL` or the Admin
//! Queue, the NVM resource that serialises them between PFs and
//! firmware, and the software checksum (Linux `i40e_nvm.c`:
//! `i40e_acquire_nvm()`, `i40e_release_nvm()`,
//! `i40e_poll_sr_srctl_done_bit()`, `i40e_read_nvm_word_srctl()`,
//! `i40e_read_nvm_aq()`, `i40e_read_nvm_word()`,
//! `i40e_read_nvm_buffer_aq()`, `i40e_calc_nvm_checksum()`,
//! `i40e_validate_nvm_checksum()`).
//!
//! Which interface a read uses is the firmware's say: `hw_caps` gives
//! X722 `AQ_SRCTL_ACCESS` (reads through the Admin Queue) and every
//! firmware with API 1.5 or later `NVM_READ_REQUIRES_LOCK`.

use hw::wait::Paced;
use hw::{ByteSource, DmaBuffer, Hal, Mmio, wait};

use crate::adminq::{Completion, Indirect};
use crate::ctrl::{Controller, LimitedBytes};
use crate::error::{Error, Fault, Invalid, Result, Step, Wait};
use crate::quirks::HwCaps;
use crate::regs::{GLNVM_SRCTL, GLNVM_SRDATA, Srctl, Srdata};
use crate::wire::aq::AqRc;
use crate::wire::cmd::{
    self, NVM_RESOURCE_ID, RESOURCE_READ, SR_SECTOR_WORDS, nvm_chunk, nvm_read_ok,
};

/// `I40E_SR_NVM_DEV_STARTER_VERSION`.
pub const SR_NVM_DEV_STARTER_VERSION: u16 = 0x18;
/// `I40E_SR_NVM_WAKE_ON_LAN`.
pub const SR_NVM_WAKE_ON_LAN: u16 = 0x19;
/// `I40E_SR_BOOT_CONFIG_PTR`.
pub const SR_BOOT_CONFIG_PTR: u16 = 0x17;
/// `I40E_NVM_OEM_VER_OFF`.
pub const NVM_OEM_VER_OFF: u16 = 0x83;
/// `I40E_SR_NVM_EETRACK_LO`.
pub const SR_NVM_EETRACK_LO: u16 = 0x2D;
/// `I40E_SR_NVM_EETRACK_HI`.
pub const SR_NVM_EETRACK_HI: u16 = 0x2E;
/// `I40E_SR_VPD_PTR`.
pub const SR_VPD_PTR: u16 = 0x2F;
/// `I40E_SR_PCIE_ALT_AUTO_LOAD_PTR`.
pub const SR_PCIE_ALT_AUTO_LOAD_PTR: u16 = 0x3E;
/// `I40E_SR_SW_CHECKSUM_WORD`.
pub const SR_SW_CHECKSUM_WORD: u16 = 0x3F;
/// `I40E_SR_VPD_MODULE_MAX_SIZE` in words.
pub const SR_VPD_MODULE_WORDS: u32 = 1024 / 2;
/// `I40E_SR_PCIE_ALT_MODULE_MAX_SIZE` in words.
pub const SR_PCIE_ALT_MODULE_WORDS: u32 = 1024 / 2;
/// `I40E_SR_SW_CHECKSUM_BASE`.
pub const SR_SW_CHECKSUM_BASE: u16 = 0xBABA;

/// Does `i40e_calc_nvm_checksum()` leave word `i` out (the checksum word
/// itself, the VPD module, the PCIe alternate auto-load module)?
#[inline]
#[must_use]
pub const fn checksum_skips(i: u32, vpd: u16, pcie_alt: u16) -> bool {
    let (v, a) = (vpd as u32, pcie_alt as u32);
    i == SR_SW_CHECKSUM_WORD as u32
        || (i >= v && i < v + SR_VPD_MODULE_WORDS)
        || (i >= a && i < a + SR_PCIE_ALT_MODULE_WORDS)
}

/// The checksum of a whole shadow RAM image (models, tests): the stored
/// word must equal it.
#[must_use]
pub fn checksum_of_image(words: &[u16]) -> u16 {
    let vpd = words.get(SR_VPD_PTR as usize).copied().unwrap_or(0);
    let alt = words
        .get(SR_PCIE_ALT_AUTO_LOAD_PTR as usize)
        .copied()
        .unwrap_or(0);
    let mut sum = 0u16;
    for (i, w) in words.iter().enumerate() {
        if !checksum_skips(i as u32, vpd, alt) {
            sum = sum.wrapping_add(*w);
        }
    }
    SR_SW_CHECKSUM_BASE.wrapping_sub(sum)
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    fn nvm_ready(&self) -> Result<()> {
        if self.detected().nvm.sr_words == 0 {
            return Err(Invalid::NotReady(Step::AdminQueue).into());
        }
        Ok(())
    }

    /// `i40e_acquire_nvm(hw, I40E_RESOURCE_READ)`: request the NVM
    /// resource; while another owner holds it (`EBUSY` with a time left),
    /// ask again every 10 ms within `nvm_resource`.
    pub async fn acquire_nvm<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let req = cmd::request_resource(NVM_RESOURCE_ID, RESOURCE_READ, 0);
        let c = self.admin(hal, req, Indirect::None).await?;
        match c.rc() {
            AqRc::Ok => return Ok(()),
            AqRc::Ebusy if cmd::resource_timeout(&c.desc) != 0 => {}
            _ => return c.ok().map(|_| ()),
        }
        let mut w = Paced::start(hal, Wait::NvmResource, self.config().timeouts.nvm_resource);
        loop {
            w.not_yet_unread().await?;
            let c = self.admin(hal, req, Indirect::None).await?;
            match c.rc() {
                AqRc::Ok => {
                    w.ready(());
                    return Ok(());
                }
                AqRc::Ebusy if cmd::resource_timeout(&c.desc) != 0 => {}
                _ => return c.ok().map(|_| ()),
            }
        }
    }

    /// `i40e_release_nvm()`: release the resource, retrying while the
    /// command fails ("rare cases when trying to release the resource
    /// results in an admin Q timeout"). Linux ignores the outcome; so does
    /// this, reporting it, except a departed device.
    pub async fn release_nvm<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let rel = cmd::release_resource(NVM_RESOURCE_ID, 0);
        let mut w = Paced::start(hal, Wait::NvmRelease, self.config().timeouts.nvm_release);
        loop {
            match self.admin(hal, rel, Indirect::None).await {
                Err(Error::Gone) => return Err(Error::Gone),
                // Only a timeout (-EIO) is retried; a firmware answer ends it.
                Err(Error::Timeout { .. } | Error::Device(Fault::AdminCritical)) => {
                    if let Err(e) = w.not_yet_unread().await {
                        // linux: i40e_release_nvm() returns void.
                        hw::ignore(hal, Wait::NvmRelease, Err::<(), _>(e));
                        return Ok(());
                    }
                }
                r => {
                    // linux: i40e_release_nvm() returns void.
                    hw::ignore(hal, Wait::NvmRelease, r.and_then(Completion::ok));
                    w.ready(());
                    return Ok(());
                }
            }
        }
    }

    /// `__i40e_read_nvm_word()`: one word, no resource handling.
    async fn read_word_raw<H: Hal + ?Sized>(&mut self, hal: &H, offset: u16) -> Result<u16> {
        let sr = self.detected().nvm.sr_words;
        if u32::from(offset) >= sr {
            return Err(Invalid::NvmRange {
                offset: u32::from(offset),
                words: 1,
                size: sr,
            }
            .into());
        }
        if self.detected().caps.contains(HwCaps::AQ_SRCTL_ACCESS) {
            // i40e_read_nvm_word_aq()
            let d = cmd::nvm_read(0, 2 * u32::from(offset), 2, true).ok_or(Invalid::NvmRange {
                offset: u32::from(offset),
                words: 1,
                size: sr,
            })?;
            self.command(hal, d, Indirect::Recv(2)).await?;
            return Ok(self.aq_mut().response().u16_at(0));
        }
        // i40e_read_nvm_word_srctl()
        let t = self.config().timeouts.srctl_done;
        wait::bit(
            hal,
            Wait::SrctlDone,
            self.regs(),
            GLNVM_SRCTL,
            Srctl::DONE,
            true,
            t,
        )
        .await?;
        self.regs().write(
            GLNVM_SRCTL,
            Srctl(0)
                .with(Srctl::ADDR, u32::from(offset))
                .with(Srctl::START, 1),
        );
        wait::bit(
            hal,
            Wait::SrctlDone,
            self.regs(),
            GLNVM_SRCTL,
            Srctl::DONE,
            true,
            t,
        )
        .await?;
        let d: Srdata = self.regs().read(GLNVM_SRDATA);
        if d.0 == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(d.get(Srdata::RDDATA) as u16)
    }

    /// `i40e_read_nvm_word()`: one shadow RAM word, holding the NVM
    /// resource around it when firmware requires.
    pub async fn read_nvm_word<H: Hal + ?Sized>(&mut self, hal: &H, offset: u16) -> Result<u16> {
        self.nvm_ready()?;
        let lock = self
            .detected()
            .caps
            .contains(HwCaps::NVM_READ_REQUIRES_LOCK);
        if lock {
            self.acquire_nvm(hal).await?;
        }
        let r = self.read_word_raw(hal, offset).await;
        if lock && let Err(Error::Gone) = self.release_nvm(hal).await {
            return Err(Error::Gone);
        }
        r
    }

    /// Read `out.len()` words from `offset` (`i40e_read_nvm_buffer()`):
    /// through the Admin Queue in pieces that never cross a 4 KiB sector
    /// (or word by word through `GLNVM_SRCTL`), holding the resource.
    pub async fn read_nvm<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        offset: u16,
        out: &mut [u16],
    ) -> Result<()> {
        self.nvm_ready()?;
        let sr = self.detected().nvm.sr_words;
        let words = out.len() as u32;
        if u32::from(offset) + words > sr {
            return Err(Invalid::NvmRange {
                offset: u32::from(offset),
                words,
                size: sr,
            }
            .into());
        }
        self.acquire_nvm(hal).await?;
        let mut sink = |i: u32, w: u16| out[i as usize] = w;
        let r = self.walk(hal, u32::from(offset), words, &mut sink).await;
        if let Err(Error::Gone) = self.release_nvm(hal).await {
            return Err(Error::Gone);
        }
        r
    }

    /// Read `words` words from `offset` with the resource held, handing
    /// each to `f(index, word)`.
    async fn walk<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        offset: u32,
        words: u32,
        f: &mut (dyn FnMut(u32, u16) + Send),
    ) -> Result<()> {
        let sr = self.detected().nvm.sr_words;
        if self.detected().caps.contains(HwCaps::AQ_SRCTL_ACCESS) {
            // i40e_read_nvm_buffer_aq(): one sector at most, never across
            // one, and no more than the indirect buffer holds.
            let max = (u32::from(self.aq_mut().buf_len()) / 2).min(SR_SECTOR_WORDS);
            let (mut at, mut done) = (offset, 0u32);
            while done < words {
                let n = nvm_chunk(at, words - done).min(max);
                if !nvm_read_ok(at, n, sr) {
                    return Err(Invalid::NvmRange {
                        offset: at,
                        words: n,
                        size: sr,
                    }
                    .into());
                }
                let last = done + n >= words;
                let d =
                    cmd::nvm_read(0, 2 * at, (2 * n) as u16, last).ok_or(Invalid::NvmRange {
                        offset: at,
                        words: n,
                        size: sr,
                    })?;
                self.command(hal, d, Indirect::Recv((2 * n) as u16)).await?;
                let resp = LimitedBytes(self.aq_mut().response(), (2 * n) as usize);
                for k in 0..n {
                    f(done + k, resp.u16_at(2 * k as usize));
                }
                at += n;
                done += n;
            }
            Ok(())
        } else {
            for k in 0..words {
                let w = self.read_word_raw(hal, (offset + k) as u16).await?;
                f(k, w);
            }
            Ok(())
        }
    }

    /// `i40e_validate_nvm_checksum()`: with the NVM resource held, sum the
    /// shadow RAM (less the checksum word and the VPD and PCIe alternate
    /// modules) and compare `0xBABA - sum` with the stored word.
    pub async fn validate_nvm_checksum<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<u16> {
        self.nvm_ready()?;
        self.acquire_nvm(hal).await?;
        let r = self.checksum_held(hal).await;
        if let Err(Error::Gone) = self.release_nvm(hal).await {
            return Err(Error::Gone);
        }
        let (calculated, stored) = r?;
        if calculated != stored {
            return Err(Fault::NvmChecksum { calculated, stored }.into());
        }
        Ok(calculated)
    }

    async fn checksum_held<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<(u16, u16)> {
        let vpd = self.read_word_raw(hal, SR_VPD_PTR).await?;
        let alt = self.read_word_raw(hal, SR_PCIE_ALT_AUTO_LOAD_PTR).await?;
        let sr = self.detected().nvm.sr_words;
        let mut sum = 0u16;
        let mut add = |i: u32, w: u16| {
            if !checksum_skips(i, vpd, alt) {
                sum = sum.wrapping_add(w);
            }
        };
        self.walk(hal, 0, sr, &mut add).await?;
        let stored = self.read_word_raw(hal, SR_SW_CHECKSUM_WORD).await?;
        Ok((SR_SW_CHECKSUM_BASE.wrapping_sub(sum), stored))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn skips_follow_i40e_calc_nvm_checksum() {
        assert!(checksum_skips(0x3F, 0x1000, 0x2000));
        assert!(checksum_skips(0x1000, 0x1000, 0x2000));
        assert!(checksum_skips(0x11FF, 0x1000, 0x2000));
        assert!(!checksum_skips(0x1200, 0x1000, 0x2000));
        assert!(checksum_skips(0x21FF, 0x1000, 0x2000));
        assert!(!checksum_skips(0x3E, 0x1000, 0x2000));
    }

    proptest! {
        #[test]
        fn an_image_with_its_checksum_validates(mut img in prop::collection::vec(any::<u16>(), 0x40..0x800)) {
            img[SR_VPD_PTR as usize] = 0x7FFF;
            img[SR_PCIE_ALT_AUTO_LOAD_PTR as usize] = 0x7FFF;
            let c = checksum_of_image(&img);
            img[SR_SW_CHECKSUM_WORD as usize] = c;
            prop_assert_eq!(checksum_of_image(&img), c, "the checksum word is not summed");
        }
    }
}
