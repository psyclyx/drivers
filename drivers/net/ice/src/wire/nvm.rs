//! NVM access (Linux `ice_nvm.c` `ice_aq_read_nvm()`, `ice_read_flat_nvm()`,
//! `ice_read_sr_word()`, `ice_init_nvm()`; `ice_adminq_cmd.h`
//! `struct ice_aqc_nvm`; `ice_type.h` Shadow RAM word offsets).
//!
//! The Shadow RAM is read through NVM Read (`0x0701`) under the NVM
//! resource, at most one 4 KiB sector per command.

use crate::wire::aq::opc;
use libie::Desc;

/// `ICE_AQC_NVM_MAX_OFFSET`.
pub const MAX_OFFSET: u32 = 0x00FF_FFFF;
/// `ICE_AQC_NVM_LAST_CMD`.
pub const LAST_CMD: u8 = 1 << 0;
/// `ICE_AQC_NVM_FLASH_ONLY`.
pub const FLASH_ONLY: u8 = 1 << 7;
/// `ICE_AQC_NVM_START_POINT`: module 0, the Shadow RAM.
pub const START_POINT: u16 = 0;
/// `ICE_SR_WORDS_IN_1KB`.
pub const SR_WORDS_IN_1KB: u32 = 512;
/// `ICE_SR_SECTOR_SIZE_IN_WORDS`.
pub const SR_SECTOR_WORDS: u32 = 0x800;
/// `ICE_SR_NVM_DEV_STARTER_VER`.
pub const SR_NVM_DEV_STARTER_VER: u16 = 0x18;
/// `ICE_SR_NVM_EETRACK_LO` (`_HI` follows).
pub const SR_NVM_EETRACK_LO: u16 = 0x2D;
/// `ICE_NVM_TIMEOUT`: how long the driver asks to hold the NVM, in ms.
pub const NVM_TIMEOUT_MS: u32 = 180_000;

/// The NVM Read command for `len` bytes at byte `offset` of Shadow RAM
/// (`ice_aq_read_nvm(hw, ICE_AQC_NVM_START_POINT, .., read_shadow_ram)`);
/// `None` if the offset does not fit in 24 bits.
#[must_use]
pub const fn read(offset: u32, len: u16, last: bool) -> Option<Desc> {
    if offset > MAX_OFFSET {
        return None;
    }
    Some(
        Desc::direct(opc::NVM_READ)
            .with_p16(0, offset as u16)
            .with_p8(2, (offset >> 16) as u8)
            .with_p8(3, if last { LAST_CMD } else { 0 })
            .with_p16(4, START_POINT)
            .with_p16(6, len),
    )
}

/// The byte offset, module and length a read asks for (models).
#[must_use]
pub const fn read_args(d: &Desc) -> (u32, u16, u16) {
    (
        d.p16(0) as u32 | ((d.p8(2) as u32) << 16),
        d.p16(4),
        d.p16(6),
    )
}

/// `ice_init_nvm()`: Shadow RAM words from `GLNVM_GENS.SR_SIZE`
/// (`BIT(sr_size) * ICE_SR_WORDS_IN_1KB`).
#[must_use]
pub const fn sr_words(sr_size: u32) -> u32 {
    (1 << (sr_size & 0x7)) * SR_WORDS_IN_1KB
}

/// `ice_read_flat_nvm()`'s chunking: the bytes of the next read at byte
/// `offset` with `left` to go (never crossing a 4 KiB sector).
#[must_use]
pub const fn chunk(offset: u32, left: u32) -> u32 {
    let room = 4096 - offset % 4096;
    if left < room { left } else { room }
}

/// The NVM version words (`struct ice_nvm_info`, from Shadow RAM).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NvmVersion {
    /// `ICE_SR_NVM_DEV_STARTER_VER`: major in bits 15:12, minor in 7:0.
    pub dev_starter: u16,
    /// The EETRACK id.
    pub eetrack: u32,
}

impl NvmVersion {
    /// Major (`ICE_NVM_VER_HI_MASK`).
    #[must_use]
    pub const fn major(&self) -> u8 {
        (self.dev_starter >> 12) as u8
    }
    /// Minor (`ICE_NVM_VER_LO_MASK`).
    #[must_use]
    pub const fn minor(&self) -> u8 {
        self.dev_starter as u8
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn read_command_layout() {
        let d = read(0x01_2345, 64, true).unwrap();
        assert_eq!(read_args(&d), (0x01_2345, 0, 64));
        assert_eq!(d.p8(3), LAST_CMD);
        assert!(read(0x0100_0000, 2, true).is_none());
        assert_eq!(sr_words(5), 16 * 1024);
        assert_eq!(
            NvmVersion {
                dev_starter: 0x4028,
                eetrack: 0
            }
            .major(),
            4
        );
    }

    proptest! {
        #[test]
        fn chunks_stay_in_a_sector(offset in 0u32..0x10_0000, left in 1u32..20_000) {
            let c = chunk(offset, left);
            prop_assert!(c >= 1 && c <= left);
            prop_assert_eq!(offset / 4096, (offset + c - 1) / 4096);
        }
    }
}
