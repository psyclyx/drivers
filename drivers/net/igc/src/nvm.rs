//! The NVM through the I225 flash interface: geometry from `EECD`,
//! shadow-RAM reads through `EERD` and writes through `EEWR` (`SRWR`) in
//! bursts under the `EEP_SM` semaphore, the `0xBABA` checksum, and the
//! commit of the shadow RAM to flash (`FLUPD`/`FLUDONE`) (Linux
//! `igc_nvm.c` `igc_read_nvm_eerd()`, `igc_poll_eerd_eewr_done()`,
//! `igc_validate_nvm_checksum()`, `igc_read_mac_addr()`; `igc_i225.c`
//! `igc_read_nvm_srrd_i225()`, `igc_write_nvm_srwr()`,
//! `igc_write_nvm_srwr_i225()`, `igc_validate_nvm_checksum_i225()`,
//! `igc_update_nvm_checksum_i225()`, `igc_update_flash_i225()`,
//! `igc_pool_flash_update_done_i225()`, `igc_get_flash_presence_i225()`,
//! `igc_init_nvm_params_i225()`; `igc_base.c` `igc_init_nvm_params_base()`).
//!
//! Without flash (`EECD.FLASH_DETECTED` clear: an I225 running from its
//! iNVM, or a blank part) Linux reads `EERD` without the semaphore and has
//! no write, validate or update; so does this.
//!
//! The word transactions, the range check and the checksum arithmetic are
//! `intel-eth`'s ([`intel_eth::nvm`]); what is igc's is the geometry, the
//! flash-backed burst policy and the commit to flash.

use hw::{Diag, Mmio, Sleep, log, wait};
use intel_eth::nvm::{Eerd, check_range, word};
pub use intel_eth::nvm::{checksum_of, checksum_word, mac_from_rar};

use crate::ctx::{Hw, Semaphore};
use crate::error::{Error, Unsupported, Vocab, Wait};
use crate::regs::{EECD, EERD, EEWR, Eecd, rah, ral, swfw};

/// `igc_init_nvm_params_base()`: `1 << (SIZE_EX + 6)` words, the exponent
/// capped at 15.
#[inline]
#[must_use]
pub const fn word_size_from_eecd(eecd: Eecd) -> u16 {
    let mut size = eecd.get(Eecd::SIZE_EX) + 6;
    if size > 15 {
        size = 15;
    }
    1 << size
}

/// `igc_get_flash_presence_i225()`.
#[inline]
#[must_use]
pub const fn flash_present(eecd: Eecd) -> bool {
    eecd.is_set(Eecd::FLASH_DETECTED)
}

/// The NVM: its size and whether it is backed by flash.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Nvm {
    /// Words (`nvm->word_size`).
    pub word_size: u16,
    /// Flash detected: reads take the semaphore; writes, validation and
    /// flash update exist.
    pub flash: bool,
}

impl Nvm {
    /// From `EECD` (`igc_init_nvm_params_base()` + `_i225()`).
    #[must_use]
    pub const fn from_eecd(eecd: Eecd) -> Self {
        Self {
            word_size: word_size_from_eecd(eecd),
            flash: flash_present(eecd),
        }
    }

    /// "nvm parameter(s) out of bounds": offset past the end, too many
    /// words, or none.
    pub fn check_bounds(&self, offset: u16, words: usize) -> Result<(), Error> {
        let words = u16::try_from(words).unwrap_or(u16::MAX);
        check_range(self.word_size, offset, words).map_err(|i| Error::Invalid(i.into()))
    }

    /// `EERD` (shadow RAM reads) at the I225's flash interface.
    fn eerd<H: ?Sized, M>(hw: &Hw<'_, H, M>) -> Eerd<Vocab> {
        Eerd::new(EERD, hw.t.eerd)
    }

    /// `igc_read_nvm_eerd()`: one `EERD` transaction per word, no
    /// semaphore.
    pub async fn read_eerd<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        offset: u16,
        data: &mut [u16],
    ) -> Result<(), Error> {
        self.check_bounds(offset, data.len())?;
        Self::eerd(hw).read(hw.hal, hw.regs, offset, data).await
    }

    /// `nvm.ops.read`: `igc_read_nvm_srrd_i225()` with flash (bursts of
    /// `IGC_EERD_EEWR_MAX_COUNT` words, each under the `EEP_SM` semaphore:
    /// "We cannot hold synchronization semaphores for too long, because
    /// of forceful takeover procedure"), plain `igc_read_nvm_eerd()`
    /// without.
    pub async fn read<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        offset: u16,
        data: &mut [u16],
    ) -> Result<(), Error> {
        if !self.flash {
            return self.read_eerd(hw, offset, data).await;
        }
        self.check_bounds(offset, data.len())?;
        for (k, chunk) in data
            .chunks_mut(usize::from(word::EERD_EEWR_MAX_COUNT))
            .enumerate()
        {
            sem.acquire_swfw_sync(hw.hal, hw.regs, swfw::EEP_SM).await?;
            let at = offset + (k * usize::from(word::EERD_EEWR_MAX_COUNT)) as u16;
            let r = self.read_eerd(hw, at, chunk).await;
            sem.release_swfw_sync(hw.hal, hw.regs, swfw::EEP_SM).await;
            r?;
        }
        Ok(())
    }

    /// `igc_write_nvm_srwr()`: one `EEWR` transaction per word, polling
    /// `DONE`, no semaphore.
    pub async fn write_srwr<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        offset: u16,
        data: &[u16],
    ) -> Result<(), Error> {
        self.check_bounds(offset, data.len())?;
        Eerd::<Vocab>::new(EEWR, hw.t.eerd)
            .write(hw.hal, hw.regs, offset, data)
            .await
    }

    /// `nvm.ops.write` (`igc_write_nvm_srwr_i225()`): bursts under the
    /// semaphore. Writes the shadow RAM only; [`update_checksum`](Self::update_checksum)
    /// commits it to flash. [`Unsupported::NoFlash`] without flash.
    pub async fn write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        offset: u16,
        data: &[u16],
    ) -> Result<(), Error> {
        if !self.flash {
            return Err(Unsupported::NoFlash.into());
        }
        self.check_bounds(offset, data.len())?;
        for (k, chunk) in data
            .chunks(usize::from(word::EERD_EEWR_MAX_COUNT))
            .enumerate()
        {
            sem.acquire_swfw_sync(hw.hal, hw.regs, swfw::EEP_SM).await?;
            let at = offset + (k * usize::from(word::EERD_EEWR_MAX_COUNT)) as u16;
            let r = self.write_srwr(hw, at, chunk).await;
            sem.release_swfw_sync(hw.hal, hw.regs, swfw::EEP_SM).await;
            r?;
        }
        Ok(())
    }

    /// `igc_validate_nvm_checksum_i225()`: under one semaphore hold, sum
    /// words `0..=0x3F` and compare with `0xBABA`. Without flash there is
    /// nothing to validate (`igc_probe()` only validates when
    /// `igc_get_flash_presence_i225()`).
    pub async fn validate_checksum<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        if !self.flash {
            return Ok(());
        }
        sem.acquire_swfw_sync(hw.hal, hw.regs, swfw::EEP_SM).await?;
        let mut words = [0u16; word::CHECKSUM_REG as usize + 1];
        let r = self.read_eerd(hw, 0, &mut words).await;
        sem.release_swfw_sync(hw.hal, hw.regs, swfw::EEP_SM).await;
        r?;
        let sum = checksum_of(&words);
        if sum != word::SUM {
            return Err(crate::error::Fault::NvmChecksum { sum }.into());
        }
        Ok(())
    }

    /// `igc_update_nvm_checksum_i225()`: probe word 0 ("If this times out
    /// or fails, do not continue"), then under one semaphore hold sum words
    /// `0..0x3F` and write the completing checksum to `0x3F`; release, and
    /// commit the shadow RAM to flash.
    pub async fn update_checksum<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        if !self.flash {
            return Err(Unsupported::NoFlash.into());
        }
        let mut w0 = [0u16; 1];
        self.read_eerd(hw, 0, &mut w0).await?;
        sem.acquire_swfw_sync(hw.hal, hw.regs, swfw::EEP_SM).await?;
        let r = async {
            let mut words = [0u16; word::CHECKSUM_REG as usize];
            self.read_eerd(hw, 0, &mut words).await?;
            self.write_srwr(hw, word::CHECKSUM_REG, &[checksum_word(&words)])
                .await
        }
        .await;
        sem.release_swfw_sync(hw.hal, hw.regs, swfw::EEP_SM).await;
        r?;
        Self::update_flash(hw).await
    }

    /// `igc_update_flash_i225()`: wait for any update in flight, set
    /// `EECD.FLUPD`, wait for `FLUDONE`.
    pub async fn update_flash<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
    ) -> Result<(), Error> {
        let b = hw.t.flash_update;
        wait::bit(
            hw.hal,
            Wait::FlashUpdate,
            hw.regs,
            EECD,
            Eecd::FLUDONE,
            true,
            b,
        )
        .await?;
        hw.modify(EECD, |e| e.with(Eecd::FLUPD, 1));
        wait::bit(
            hw.hal,
            Wait::FlashUpdate,
            hw.regs,
            EECD,
            Eecd::FLUDONE,
            true,
            b,
        )
        .await?;
        log!(hw.hal, Debug, "Flash update complete");
        Ok(())
    }

    /// `igc_read_mac_addr()`: `RAR[0]` as the hardware loaded it.
    pub fn read_mac_addr_rar0<M: Mmio>(regs: &M) -> [u8; 6] {
        mac_from_rar(regs.read(ral(0)), regs.read(rah(0)).0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geometry_and_bounds() {
        assert_eq!(word_size_from_eecd(Eecd(0)), 64);
        assert_eq!(word_size_from_eecd(Eecd(0).with(Eecd::SIZE_EX, 6)), 4096);
        assert_eq!(word_size_from_eecd(Eecd(0).with(Eecd::SIZE_EX, 15)), 32768);
        let n = Nvm {
            word_size: 64,
            flash: true,
        };
        assert!(n.check_bounds(0, 64).is_ok());
        assert!(n.check_bounds(63, 1).is_ok());
        assert!(n.check_bounds(64, 1).is_err());
        assert!(n.check_bounds(10, 55).is_err());
        assert!(n.check_bounds(0, 0).is_err());
    }
}
