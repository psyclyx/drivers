//! The NVM: word reads through `EERD` (82599; X540 under the NVM
//! semaphore) or firmware's host interface (X550+), the checksum each
//! generation validates, and the NVM-held tables the driver consults
//! (Linux `ixgbe_common.c` `ixgbe_init_eeprom_params_generic()`,
//! `ixgbe_read_eerd_buffer_generic()`, `ixgbe_calc_eeprom_checksum_generic()`,
//! `ixgbe_validate_eeprom_checksum_generic()`, `ixgbe_hic_unlocked()`,
//! `ixgbe_get_device_caps_generic()`; `ixgbe_x540.c`
//! `ixgbe_read_eerd_X540()`, `ixgbe_calc_eeprom_checksum_X540()`;
//! `ixgbe_x550.c` `ixgbe_read_ee_hostif_buffer_X550()`,
//! `ixgbe_calc_checksum_X550()`; `ixgbe_phy.c`
//! `ixgbe_get_sfp_init_sequence_offsets()`; `ixgbe_82599.c`
//! `ixgbe_verify_lesm_fw_enabled_82599()`).
//!
//! The three checksums are one walk ([`Walk`]): a pure state machine that
//! says which words it wants next and folds them in, driven over a device
//! by [`Nvm::calc_checksum`] and over an image by [`checksum_of_image`]
//! (models, proofs). The walk reads each word once (Linux's generic and
//! X540 variants read the pointer words twice).

use hw::{Diag, Mmio, Sleep, wait};

use crate::ctx::Hw;
use crate::error::{Error, Fault, Invalid, Result, Vocab, Wait};
use crate::quirks::{ChecksumKind, MacInfo, NvmAccess};
use crate::regs::{self, Eec, FWSTS, FWSTS_FWRI, HICR, Hicr};
use crate::sem::{Semaphore, gssr};
use crate::wire::hostif;

/// NVM word addresses (`ixgbe_type.h`).
pub mod word {
    /// `IXGBE_PCIE_ANALOG_PTR`: the first pointer the generic and X540
    /// checksums follow.
    pub const PCIE_ANALOG_PTR: u16 = 0x03;
    /// `IXGBE_PCIE_ANALOG_PTR_X550`.
    pub const PCIE_ANALOG_PTR_X550: u16 = 0x02;
    /// `IXGBE_PHY_PTR` (skipped by X540+).
    pub const PHY_PTR: u16 = 0x04;
    /// `IXGBE_OPTION_ROM_PTR` (skipped by X540+).
    pub const OPTION_ROM_PTR: u16 = 0x05;
    /// `IXGBE_PCIE_GENERAL_PTR`.
    pub const PCIE_GENERAL_PTR: u16 = 0x06;
    /// `IXGBE_PCIE_CONFIG0_PTR`.
    pub const PCIE_CONFIG0_PTR: u16 = 0x07;
    /// `IXGBE_PCIE_CONFIG1_PTR`.
    pub const PCIE_CONFIG1_PTR: u16 = 0x08;
    /// `IXGBE_FW_PTR`: the firmware module pointer (never checksummed).
    pub const FW_PTR: u16 = 0x0F;
    /// `IXGBE_PHY_INIT_OFFSET_NL`: the SFP+ PHY init list.
    pub const PHY_INIT_OFFSET_NL: u16 = 0x2B;
    /// `IXGBE_DEVICE_CAPS`.
    pub const DEVICE_CAPS: u16 = 0x2C;
    /// `IXGBE_EEPROM_CHECKSUM`.
    pub const CHECKSUM: u16 = 0x3F;
    /// `IXGBE_EEPROM_LAST_WORD`: the X550 header's last word.
    pub const LAST_WORD: u16 = 0x41;
    /// `IXGBE_EEPROM_SUM`.
    pub const SUM: u16 = 0xBABA;
    /// `IXGBE_IXGBE_PCIE_GENERAL_SIZE`.
    pub const PCIE_GENERAL_SIZE: u16 = 0x24;
    /// `IXGBE_PCIE_CONFIG_SIZE`.
    pub const PCIE_CONFIG_SIZE: u16 = 0x08;
    /// `IXGBE_PHY_INIT_END_NL`: the end of the PHY init list and of each
    /// init sequence.
    pub const PHY_INIT_END_NL: u16 = 0xFFFF;
    /// `IXGBE_FW_LESM_PARAMETERS_PTR`: within the firmware module.
    pub const FW_LESM_PARAMETERS_PTR: u16 = 0x2;
    /// `IXGBE_FW_LESM_STATE_1`: within the LESM parameters.
    pub const FW_LESM_STATE_1: u16 = 0x1;
    /// `IXGBE_FW_LESM_STATE_ENABLED`.
    pub const FW_LESM_STATE_ENABLED: u16 = 0x8000;
    /// `IXGBE_DEVICE_CAPS_ALLOW_ANY_SFP`.
    pub const DEVICE_CAPS_ALLOW_ANY_SFP: u16 = 0x1;
}

/// Words a [`Walk`] asks for at once at most (the X550 header,
/// `0..=IXGBE_EEPROM_LAST_WORD`).
pub const WALK_CHUNK: u16 = word::LAST_WORD + 1;

/// What the checksum walk wants next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// Read `len` (1..=[`WALK_CHUNK`]) words from `offset` and pass them to
    /// [`Walk::step`].
    Read {
        /// First word.
        offset: u16,
        /// Words.
        len: u16,
    },
    /// The checksum word the NVM should hold (`IXGBE_EEPROM_SUM` minus
    /// the sum), and the one it does hold.
    Done {
        /// Calculated.
        calculated: u16,
        /// Stored at `IXGBE_EEPROM_CHECKSUM`.
        stored: u16,
    },
    /// A section reaches past `u16` words: an NVM Linux would loop on.
    Overflow,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Header,
    /// Next pointer index to consider.
    Pointer(u16),
    /// Waiting for the length word of the section at `ptr`, pointer `i`.
    Length {
        i: u16,
        ptr: u16,
    },
    /// Summing words `next..end` (exclusive), then pointer `i + 1`.
    Section {
        i: u16,
        next: u32,
        end: u32,
    },
    Done,
}

/// The checksum walk for one NVM layout: a pure state machine over the
/// words it asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Walk {
    kind: ChecksumKind,
    word_size: u32,
    sum: u16,
    stored: u16,
    /// The pointer words `0..0x10` from the header.
    ptrs: [u16; 16],
    phase: Phase,
}

impl Walk {
    /// A walk over an NVM of `word_size` words.
    #[must_use]
    pub const fn new(kind: ChecksumKind, word_size: u16) -> Self {
        Self {
            kind,
            word_size: word_size as u32,
            sum: 0,
            stored: 0,
            ptrs: [0; 16],
            phase: Phase::Header,
        }
    }

    const fn header_len(&self) -> u16 {
        match self.kind {
            ChecksumKind::X550 => word::LAST_WORD + 1,
            _ => word::CHECKSUM + 1,
        }
    }

    const fn first_pointer(&self) -> u16 {
        match self.kind {
            ChecksumKind::X550 => word::PCIE_ANALOG_PTR_X550,
            _ => word::PCIE_ANALOG_PTR,
        }
    }

    /// Fold in `words` (the answer to the previous [`Step::Read`]; empty
    /// on the first call) and say what is next.
    pub fn step(&mut self, words: &[u16]) -> Step {
        match self.phase {
            Phase::Header => {
                if words.is_empty() {
                    return Step::Read {
                        offset: 0,
                        len: self.header_len(),
                    };
                }
                for (i, w) in words.iter().enumerate() {
                    let i = i as u16;
                    // generic/X540: words 0..0x3F; X550: 0..=0x41 but 0x3F.
                    if i == word::CHECKSUM {
                        self.stored = *w;
                    } else {
                        self.sum = self.sum.wrapping_add(*w);
                    }
                    if (i as usize) < self.ptrs.len() {
                        self.ptrs[i as usize] = *w;
                    }
                }
                self.phase = Phase::Pointer(self.first_pointer());
                self.next_pointer()
            }
            Phase::Length { i, ptr } => {
                let len = words.first().copied().unwrap_or(0xFFFF);
                let past = u32::from(ptr) + u32::from(len) >= self.word_size;
                let skip = len == 0xFFFF
                    || len == 0
                    || (!matches!(self.kind, ChecksumKind::Generic) && past);
                if skip {
                    self.phase = Phase::Pointer(i + 1);
                    return self.next_pointer();
                }
                let next = u32::from(ptr) + 1;
                let end = next + u32::from(len);
                if end > 0x1_0000 {
                    self.phase = Phase::Done;
                    return Step::Overflow;
                }
                self.phase = Phase::Section { i, next, end };
                self.section_read()
            }
            Phase::Section { i, next, end } => {
                for w in words {
                    self.sum = self.sum.wrapping_add(*w);
                }
                let next = next + words.len() as u32;
                if next >= end {
                    self.phase = Phase::Pointer(i + 1);
                    return self.next_pointer();
                }
                self.phase = Phase::Section { i, next, end };
                self.section_read()
            }
            Phase::Pointer(_) => self.next_pointer(),
            Phase::Done => self.done(),
        }
    }

    fn done(&mut self) -> Step {
        self.phase = Phase::Done;
        Step::Done {
            calculated: word::SUM.wrapping_sub(self.sum),
            stored: self.stored,
        }
    }

    fn section_read(&self) -> Step {
        match self.phase {
            Phase::Section { next, end, .. } => Step::Read {
                offset: next as u16,
                len: (end - next).min(u32::from(WALK_CHUNK)) as u16,
            },
            _ => Step::Overflow,
        }
    }

    /// Find the next pointer worth following and ask for what it needs.
    fn next_pointer(&mut self) -> Step {
        let Phase::Pointer(mut i) = self.phase else {
            return self.done();
        };
        while i < word::FW_PTR {
            let skip_ptr = !matches!(self.kind, ChecksumKind::Generic)
                && (i == word::PHY_PTR || i == word::OPTION_ROM_PTR);
            let ptr = self.ptrs[i as usize];
            let invalid = ptr == 0xFFFF
                || ptr == 0
                || (!matches!(self.kind, ChecksumKind::Generic)
                    && u32::from(ptr) >= self.word_size);
            if skip_ptr || invalid {
                i += 1;
                continue;
            }
            let fixed = match (self.kind, i) {
                (ChecksumKind::X550, word::PCIE_GENERAL_PTR) => word::PCIE_GENERAL_SIZE,
                (ChecksumKind::X550, word::PCIE_CONFIG0_PTR | word::PCIE_CONFIG1_PTR) => {
                    word::PCIE_CONFIG_SIZE
                }
                _ => 0,
            };
            if fixed != 0 {
                // X550 fixed-size sections start at the pointer itself.
                let next = u32::from(ptr);
                self.phase = Phase::Section {
                    i,
                    next,
                    end: next + u32::from(fixed),
                };
                return self.section_read();
            }
            self.phase = Phase::Length { i, ptr };
            return Step::Read {
                offset: ptr,
                len: 1,
            };
        }
        self.done()
    }
}

/// Why a checksum could not be computed over an image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageError {
    /// The walk asked for words past the image.
    OutOfRange {
        /// First word.
        offset: u16,
        /// Words.
        len: u16,
    },
    /// A section past `u16` words.
    Overflow,
}

/// The checksum walk over an NVM image (models, proofs): `(calculated,
/// stored)`.
pub fn checksum_of_image(kind: ChecksumKind, image: &[u16]) -> Result<(u16, u16), ImageError> {
    let ws = u16::try_from(image.len()).unwrap_or(u16::MAX);
    let mut w = Walk::new(kind, ws);
    let mut words: &[u16] = &[];
    loop {
        match w.step(words) {
            Step::Read { offset, len } => {
                let s = usize::from(offset);
                let e = s + usize::from(len);
                words = image
                    .get(s..e)
                    .ok_or(ImageError::OutOfRange { offset, len })?;
            }
            Step::Done { calculated, stored } => return Ok((calculated, stored)),
            Step::Overflow => return Err(ImageError::Overflow),
        }
    }
}

/// The NVM of one port: how to reach it, its size and its checksum
/// layout. Holds no device state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Nvm {
    /// How words are read.
    pub access: NvmAccess,
    /// The checksum layout.
    pub checksum: ChecksumKind,
    /// Words (`eeprom.word_size`).
    pub word_size: u16,
    eerd: intel_eth::nvm::Eerd<Vocab>,
}

impl Nvm {
    /// `ixgbe_init_eeprom_params_*()`: the size from `EEC.SIZE`.
    #[must_use]
    pub fn probe(eec: Eec, mac: &MacInfo, t: &crate::ctrl::Timeouts) -> Self {
        let ws = eec.word_size().min(u32::from(u16::MAX)) as u16;
        Self {
            access: mac.nvm,
            checksum: mac.checksum,
            word_size: ws,
            eerd: intel_eth::nvm::Eerd::new(regs::EERD, t.eerd_done),
        }
    }

    /// Read `data.len()` words from `offset` (`eeprom.ops.read_buffer`),
    /// taking whatever semaphore the access needs.
    pub async fn read<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        offset: u16,
        data: &mut [u16],
    ) -> Result<()> {
        intel_eth::nvm::check_range(self.word_size, offset, data.len() as u16)
            .map_err(|e| Error::Invalid(Invalid::from(e)))?;
        match self.access {
            NvmAccess::Eerd => self.eerd.read(hw.hal, hw.regs, offset, data).await,
            NvmAccess::EerdLocked => {
                sem.acquire(hw, gssr::EEP_SM).await?;
                let r = self.eerd.read(hw.hal, hw.regs, offset, data).await;
                sem.release(hw, gssr::EEP_SM).await;
                r
            }
            NvmAccess::HostIf => self.read_hostif(hw, sem, offset, data).await,
        }
    }

    /// One word.
    pub async fn read_word<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        offset: u16,
    ) -> Result<u16> {
        let mut w = [0u16];
        self.read(hw, sem, offset, &mut w).await?;
        Ok(w[0])
    }

    /// `ixgbe_read_ee_hostif_buffer_X550()`: under `SW_MNG_SM | EEP_SM`,
    /// one shadow-RAM read command per [`hostif::MAX_READ_WORDS`].
    async fn read_hostif<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        offset: u16,
        data: &mut [u16],
    ) -> Result<()> {
        let mask = gssr::SW_MNG_SM | gssr::EEP_SM;
        sem.acquire(hw, mask).await?;
        let r = Self::read_hostif_unlocked(hw, offset, data).await;
        sem.release(hw, mask).await;
        r
    }

    async fn read_hostif_unlocked<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
        offset: u16,
        data: &mut [u16],
    ) -> Result<()> {
        let mut done = 0usize;
        while done < data.len() {
            let n = (data.len() - done).min(usize::from(hostif::MAX_READ_WORDS));
            let cmd = hostif::read_shadow_ram(offset.wrapping_add(done as u16), n as u16);
            host_interface_command(hw, &cmd).await?;
            for i in 0..n {
                let (dw, high) = hostif::data_position(i);
                let v = hw.read(regs::flex_mng(dw));
                data[done + i] = if high { (v >> 16) as u16 } else { v as u16 };
            }
            done += n;
        }
        Ok(())
    }

    /// `eeprom.ops.calc_checksum` + the stored word, under one NVM
    /// semaphore hold where the access needs one (X540: "we do not want to
    /// take the synchronization semaphores twice").
    pub async fn calc_checksum<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
    ) -> Result<(u16, u16)> {
        let mask = match self.access {
            NvmAccess::Eerd => 0,
            NvmAccess::EerdLocked => gssr::EEP_SM,
            NvmAccess::HostIf => gssr::SW_MNG_SM | gssr::EEP_SM,
        };
        if mask != 0 {
            sem.acquire(hw, mask).await?;
        }
        let r = self.walk_unlocked(hw).await;
        if mask != 0 {
            sem.release(hw, mask).await;
        }
        r
    }

    async fn walk_unlocked<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
    ) -> Result<(u16, u16)> {
        let mut walk = Walk::new(self.checksum, self.word_size);
        let mut buf = [0u16; WALK_CHUNK as usize];
        let mut n = 0usize;
        loop {
            match walk.step(&buf[..n]) {
                Step::Read { offset, len } => {
                    n = usize::from(len);
                    intel_eth::nvm::check_range(self.word_size, offset, len)
                        .map_err(|e| Error::Invalid(Invalid::from(e)))?;
                    match self.access {
                        NvmAccess::HostIf => {
                            Self::read_hostif_unlocked(hw, offset, &mut buf[..n]).await?;
                        }
                        _ => {
                            self.eerd
                                .read(hw.hal, hw.regs, offset, &mut buf[..n])
                                .await?;
                        }
                    }
                }
                Step::Done { calculated, stored } => return Ok((calculated, stored)),
                Step::Overflow => {
                    return Err(Invalid::NvmRange {
                        offset: 0,
                        words: u16::MAX,
                        word_size: self.word_size,
                    }
                    .into());
                }
            }
        }
    }

    /// `eeprom.ops.validate_checksum`: Linux first reads word 0 ("If this
    /// times out or fails, do not continue or we could be in for a very
    /// long wait"), then compares.
    pub async fn validate_checksum<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
    ) -> Result<u16> {
        let _ = self.read_word(hw, sem, 0).await?;
        let (calculated, stored) = self.calc_checksum(hw, sem).await?;
        if calculated != stored {
            if hw.is_gone() {
                return Err(Error::Gone);
            }
            return Err(Fault::NvmChecksum { calculated, stored }.into());
        }
        Ok(calculated)
    }

    /// `ixgbe_get_device_caps_generic()`: the device capabilities word.
    pub async fn device_caps<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
    ) -> Result<u16> {
        self.read_word(hw, sem, word::DEVICE_CAPS).await
    }

    /// `ixgbe_verify_lesm_fw_enabled_82599()`: does firmware run the link
    /// establishment state machine (then `AUTOC` writes need `MAC_CSR_SM`)?
    /// A read error or an invalid pointer is "no", as in Linux.
    pub async fn lesm_enabled<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
    ) -> Result<bool> {
        let valid = |w: u16| w != 0 && w != 0xFFFF;
        let fw = match self.read_word(hw, sem, word::FW_PTR).await {
            Ok(w) if valid(w) => w,
            Err(Error::Gone) => return Err(Error::Gone),
            _ => return Ok(false),
        };
        let params = match self
            .read_word(hw, sem, fw.wrapping_add(word::FW_LESM_PARAMETERS_PTR))
            .await
        {
            Ok(w) if valid(w) => w,
            Err(Error::Gone) => return Err(Error::Gone),
            _ => return Ok(false),
        };
        match self
            .read_word(hw, sem, params.wrapping_add(word::FW_LESM_STATE_1))
            .await
        {
            Ok(s) => Ok(s & word::FW_LESM_STATE_ENABLED != 0),
            Err(Error::Gone) => Err(Error::Gone),
            Err(_) => Ok(false),
        }
    }

    /// `ixgbe_get_sfp_init_sequence_offsets()`: the word before the init
    /// sequence for module type `sfp_type` (already mapped to its init
    /// kind), from the NVM's PHY init list.
    pub async fn sfp_init_sequence<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        sfp_type: u16,
    ) -> Result<u16> {
        let list = self.read_word(hw, sem, word::PHY_INIT_OFFSET_NL).await?;
        if list == 0 || list == 0xFFFF {
            return Err(Fault::SfpInitSequence { sfp_type }.into());
        }
        // "Shift offset to first ID word"
        let mut at = list.wrapping_add(1);
        let mut id = self.read_word(hw, sem, at).await?;
        while id != word::PHY_INIT_END_NL {
            if id == sfp_type {
                let data = self.read_word(hw, sem, at.wrapping_add(1)).await?;
                if data == 0 || data == 0xFFFF {
                    // "SFP+ module not supported"
                    return Err(Fault::SfpInitSequence { sfp_type }.into());
                }
                return Ok(data);
            }
            // The list only moves forward; one past the NVM is a range error.
            at = at.checked_add(2).ok_or(Invalid::NvmRange {
                offset: at,
                words: 2,
                word_size: self.word_size,
            })?;
            id = self.read_word(hw, sem, at).await?;
        }
        // "No matching SFP+ module found"
        Err(Fault::SfpInitSequence { sfp_type }.into())
    }
}

/// `ixgbe_hic_unlocked()`: write a command block into `FLEX_MNG`, set
/// `HICR.C`, wait for firmware to clear it, check `HICR.SV`. The caller
/// holds `SW_MNG_SM`.
pub async fn host_interface_command<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    block: &[u32],
) -> Result<()> {
    let len = block.len() * 4;
    if block.is_empty() || len > hostif::MAX_BLOCK_BYTES {
        return Err(Invalid::HostIfLength(len).into());
    }
    // "Set bit 9 of FWSTS clearing FW reset indication"
    let fwsts = hw.read(FWSTS);
    hw.write(FWSTS, fwsts | FWSTS_FWRI);
    let hicr = hw.read(HICR);
    if hicr.is_all_ones() {
        return Err(Error::Gone);
    }
    if !hicr.is_set(Hicr::EN) {
        // linux: "IXGBE_HOST_EN bit disabled."
        return Err(Fault::HostIfDisabled.into());
    }
    for (i, d) in block.iter().enumerate() {
        hw.write(regs::flex_mng(i), *d);
    }
    // "Setting this bit tells the ARC that a new command is pending."
    hw.write(HICR, hicr.with(Hicr::C, 1));
    wait::bit(
        hw.hal,
        Wait::HostIf,
        hw.regs,
        HICR,
        Hicr::C,
        false,
        hw.t.host_if,
    )
    .await?;
    let hicr = hw.read(HICR);
    if hicr.is_all_ones() {
        return Err(Error::Gone);
    }
    if !hicr.is_set(Hicr::SV) {
        return Err(Fault::HostIfStatus { hicr: hicr.0 }.into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;
    use std::vec::Vec;

    fn image(kind: ChecksumKind, words: usize) -> Vec<u16> {
        let mut w = vec![0u16; words];
        for (i, x) in w.iter_mut().enumerate().take(0x42) {
            *x = (i as u16).wrapping_mul(0x101);
        }
        // pointers: 3 -> 0x80 (len 4), 4 (PHY) -> 0x90 (len 2), 6 -> 0xA0
        w[2..0x10].fill(0);
        w[3] = 0x80;
        w[0x80] = 4;
        w[4] = 0x90;
        w[0x90] = 2;
        w[6] = 0xA0;
        w[0xA0] = 3;
        for (i, x) in w.iter_mut().enumerate().skip(0x81).take(0x40) {
            *x = i as u16;
        }
        let _ = kind;
        w
    }

    /// Linux's three loops, transcribed.
    fn linux(kind: ChecksumKind, w: &[u16]) -> u16 {
        let ws = w.len() as u32;
        let mut sum = 0u16;
        match kind {
            ChecksumKind::Generic | ChecksumKind::X540 => {
                for x in &w[..0x3F] {
                    sum = sum.wrapping_add(*x);
                }
                for i in 3..0x0F {
                    if kind == ChecksumKind::X540 && (i == 4 || i == 5) {
                        continue;
                    }
                    let p = w[i];
                    if p == 0xFFFF || p == 0 || (kind == ChecksumKind::X540 && u32::from(p) >= ws) {
                        continue;
                    }
                    let l = w[p as usize];
                    if l == 0xFFFF
                        || l == 0
                        || (kind == ChecksumKind::X540 && u32::from(p) + u32::from(l) >= ws)
                    {
                        continue;
                    }
                    for j in p + 1..=p + l {
                        sum = sum.wrapping_add(w[j as usize]);
                    }
                }
            }
            ChecksumKind::X550 => {
                for (i, x) in w.iter().enumerate().take(0x42) {
                    if i != 0x3F {
                        sum = sum.wrapping_add(*x);
                    }
                }
                for i in 2..0x0F {
                    if i == 4 || i == 5 {
                        continue;
                    }
                    let p = w[i];
                    if p == 0xFFFF || p == 0 || u32::from(p) >= ws {
                        continue;
                    }
                    let size = match i {
                        6 => 0x24,
                        7 | 8 => 8,
                        _ => 0,
                    };
                    if size != 0 {
                        for j in 0..size {
                            sum = sum.wrapping_add(w[p as usize + j]);
                        }
                    } else {
                        let l = w[p as usize];
                        if l == 0xFFFF || l == 0 || u32::from(p) + u32::from(l) >= ws {
                            continue;
                        }
                        for j in 1..=l as usize {
                            sum = sum.wrapping_add(w[p as usize + j]);
                        }
                    }
                }
            }
        }
        word::SUM.wrapping_sub(sum)
    }

    #[test]
    fn walks_equal_linux_loops() {
        for kind in [
            ChecksumKind::Generic,
            ChecksumKind::X540,
            ChecksumKind::X550,
        ] {
            let w = image(kind, 0x200);
            let (c, s) = checksum_of_image(kind, &w).unwrap();
            assert_eq!(c, linux(kind, &w), "{kind:?}");
            assert_eq!(s, w[0x3F]);
        }
        // The X540 skips the PHY section the generic one sums.
        let w = image(ChecksumKind::Generic, 0x200);
        assert_ne!(
            checksum_of_image(ChecksumKind::Generic, &w).unwrap().0,
            checksum_of_image(ChecksumKind::X540, &w).unwrap().0
        );
        // A generic section past the image is a range error, not a panic.
        let mut w = image(ChecksumKind::Generic, 0x100);
        w[7] = 0xF0;
        w[0xF0] = 0x40;
        assert!(matches!(
            checksum_of_image(ChecksumKind::Generic, &w),
            Err(ImageError::OutOfRange { .. })
        ));
        assert_eq!(
            linux(ChecksumKind::X540, &w),
            checksum_of_image(ChecksumKind::X540, &w).unwrap().0
        );
    }

    proptest::proptest! {
        #[test]
        fn walk_equals_linux_on_random_images(
            seed in proptest::collection::vec(proptest::prelude::any::<u16>(), 0x200),
            ptrs in proptest::collection::vec(0u16..0x200, 14),
            lens in proptest::collection::vec(0u16..0x40, 14),
            kind in 0usize..3,
        ) {
            let kind = [ChecksumKind::Generic, ChecksumKind::X540, ChecksumKind::X550][kind];
            let mut w = seed;
            for i in 0..14 {
                w[2 + i] = ptrs[i];
                let p = ptrs[i] as usize;
                if p > 0x41 { w[p] = lens[i]; }
            }
            if let Ok((c, _)) = checksum_of_image(kind, &w) {
                proptest::prop_assert_eq!(c, linux(kind, &w));
            }
        }
    }
}
