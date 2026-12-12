//! SFP modules behind the `I2CCMD` engine (82575, 82576, 82580, I350
//! SerDes and SGMII ports): the command encodings and replies of
//! `igb_read_sfp_data_byte()` and `igb_read_phy_reg_i2c()`
//! (`e1000_phy.c`), the medium Linux picks from the module's SFF-8472
//! bytes (`igb_set_sfp_media_type_82575()`, `e1000_82575.c`), and the
//! word arithmetic of `igb_get_module_eeprom()` (`igb_ethtool.c`). The
//! SFF-8472 vocabulary itself (offsets, identifier and compliance codes,
//! the module-info decision) is the `sff` crate's, shared with ixgbe.
//!
//! Pure only: Linux reads the module solely on non-copper media
//! (`igb_get_module_info()` returns `-EOPNOTSUPP` on copper;
//! `igb_set_sfp_media_type_82575()` runs only for SGMII and PCIe-SerDes
//! link modes), and [`Controller::new`](crate::ctrl::Controller::new)
//! refuses those ports ([`Unsupported::SerdesLink`](crate::Unsupported)).
//! The register sequence (power the cage, poll `READY` under a bound,
//! restore `CTRL_EXT`) lands with SerDes/SGMII attach, over these
//! functions; see the README's known gaps.

use sff::{eth, identifier};

use crate::quirks::MediaType;
use crate::regs::I2ccmd;

/// `E1000_I2CCMD_PHY_TIMEOUT`: polls of `READY`, 50 µs apart.
pub const POLLS: u32 = 200;

/// The highest SFP byte address (`E1000_I2CCMD_SFP_DIAG_ADDR(255)`).
pub const SFP_ADDR_MAX: u16 = 0x1FF;

/// `igb_read_sfp_data_byte()`'s command: read byte `offset` of the
/// module, `0..0x100` on the `0xA0` page, `0x100..0x200` on the `0xA2`
/// page (`E1000_I2CCMD_SFP_DATA_ADDR`/`_DIAG_ADDR`, the linear layout of
/// [`sff::locate`]). `None` above [`SFP_ADDR_MAX`] (Linux: "I2CCMD
/// command address exceeds upper limit").
#[inline]
#[must_use]
pub const fn sfp_read(offset: u16) -> Option<I2ccmd> {
    match sff::locate(offset) {
        Some((page, byte)) => Some(
            I2ccmd(0)
                .with(I2ccmd::REG_ADDR, byte as u32)
                .with(I2ccmd::PHY_ADDR, (page == sff::addr::A2) as u32)
                .with(I2ccmd::OPCODE_READ, 1),
        ),
        None => None,
    }
}

/// `igb_read_phy_reg_i2c()`'s command: read the 16-bit register
/// `offset` of the SGMII PHY (or the module) at `phy_addr`.
#[inline]
#[must_use]
pub const fn phy_read(phy_addr: u8, offset: u8) -> I2ccmd {
    I2ccmd(0)
        .with(I2ccmd::REG_ADDR, offset as u32)
        .with(I2ccmd::PHY_ADDR, phy_addr as u32)
        .with(I2ccmd::OPCODE_READ, 1)
}

/// What one poll of `I2CCMD` says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    /// `READY` clear: poll again (up to [`POLLS`] times).
    Busy,
    /// `ERROR` set (Linux: "I2CCMD Error bit set", `-E1000_ERR_PHY`).
    Failed,
    /// Done; the `DATA` field.
    Done(u16),
}

/// Decode a poll of `I2CCMD`: `READY` first, then `ERROR`, as Linux
/// checks them.
#[inline]
#[must_use]
pub const fn reply(r: I2ccmd) -> Reply {
    if r.get(I2ccmd::READY) == 0 {
        Reply::Busy
    } else if r.get(I2ccmd::ERROR) != 0 {
        Reply::Failed
    } else {
        Reply::Done(r.get(I2ccmd::DATA) as u16)
    }
}

/// `igb_read_sfp_data_byte()`'s byte: the low byte of `DATA`.
#[inline]
#[must_use]
pub const fn sfp_byte(data: u16) -> u8 {
    data as u8
}

/// `igb_read_phy_reg_i2c()`'s value: "Need to byte-swap the 16-bit
/// value" (the register's first byte on the bus is its high byte).
#[inline]
#[must_use]
pub const fn phy_word(data: u16) -> u16 {
    data.swap_bytes()
}

/// `igb_get_module_eeprom()`: the words to read for `len` bytes at
/// `offset` of the dump, `(first, last)` inclusive, each read at byte
/// address `2 * word`; the dump starts `offset & 1` bytes into the first
/// word. `None` for an empty request (`-EINVAL`) or one past the
/// SFF-8472 dump.
#[inline]
#[must_use]
pub const fn eeprom_words(offset: u16, len: u16) -> Option<(u16, u16)> {
    if len == 0 || offset as u32 + len as u32 > sff::Module::Sff8472.eeprom_len() as u32 {
        return None;
    }
    Some((offset >> 1, (offset + len - 1) >> 1))
}

/// What `igb_set_sfp_media_type_82575()` concludes from the module.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SfpMedia {
    /// `hw->phy.media_type`.
    pub media: MediaType,
    /// `dev_spec->sgmii_active`: the port runs SGMII to the module.
    pub sgmii_active: bool,
    /// `dev_spec->module_plugged`: an SFP or SFF answered.
    pub module_plugged: bool,
}

/// `igb_set_sfp_media_type_82575()` from byte 0 (identifier) and byte 6
/// (`struct e1000_sfp_flags`): 1000BASE-SX/LX optics are SerDes,
/// 100BASE-FX/LX optics SerDes over SGMII, a 1000BASE-T module copper
/// over SGMII; any other SFP is unknown (Linux: "PHY module has not been
/// recognized"), as is anything that is not an SFP or SFF.
#[inline]
#[must_use]
pub const fn sfp_media(id: u8, flags: u8) -> SfpMedia {
    let unknown = SfpMedia {
        media: MediaType::Unknown,
        sgmii_active: false,
        module_plugged: false,
    };
    if id != identifier::SFP && id != identifier::SFF {
        return unknown;
    }
    let (media, sgmii_active) = if flags & (eth::BASE_LX_1000 | eth::BASE_SX_1000) != 0 {
        (MediaType::InternalSerdes, false)
    } else if flags & (eth::BASE_FX_100 | eth::BASE_LX_100) != 0 {
        (MediaType::InternalSerdes, true)
    } else if flags & eth::BASE_T_1000 != 0 {
        (MediaType::Copper, true)
    } else {
        (MediaType::Unknown, false)
    };
    SfpMedia {
        media,
        sgmii_active,
        module_plugged: true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// Linux's macros: `(offset << E1000_I2CCMD_REG_ADDR_SHIFT) |
    /// E1000_I2CCMD_OPCODE_READ`.
    fn linux_sfp(offset: u16) -> u32 {
        (u32::from(offset) << 16) | 0x0800_0000
    }

    #[test]
    fn encodings_are_linux() {
        assert_eq!(sfp_read(0).unwrap().0, 0x0800_0000);
        assert_eq!(sfp_read(0x106).unwrap().0, linux_sfp(0x106));
        assert_eq!(sfp_read(0x200), None);
        assert_eq!(
            phy_read(0x56 & 7, 0x5E).0,
            (0x5E << 16) | (6 << 24) | 0x0800_0000
        );
        assert_eq!(reply(I2ccmd(0x0000_00AB)), Reply::Busy);
        assert_eq!(reply(I2ccmd(0xA000_00AB)), Reply::Failed);
        assert_eq!(reply(I2ccmd(0x2000_12AB)), Reply::Done(0x12AB));
        assert_eq!(sfp_byte(0x12AB), 0xAB);
        assert_eq!(phy_word(0x12AB), 0xAB12);
        assert_eq!(eeprom_words(1, 4), Some((0, 2)));
        assert_eq!(eeprom_words(0, 0), None);
        assert_eq!(eeprom_words(510, 2), Some((255, 255)));
        assert_eq!(eeprom_words(510, 3), None);
    }

    #[test]
    fn media_follows_igb_set_sfp_media_type_82575() {
        let m = sfp_media(identifier::SFP, eth::BASE_SX_1000);
        assert_eq!(
            (m.media, m.sgmii_active, m.module_plugged),
            (MediaType::InternalSerdes, false, true)
        );
        let m = sfp_media(identifier::SFF, eth::BASE_FX_100);
        assert_eq!((m.media, m.sgmii_active), (MediaType::InternalSerdes, true));
        let m = sfp_media(identifier::SFP, eth::BASE_T_1000);
        assert_eq!((m.media, m.sgmii_active), (MediaType::Copper, true));
        // 1000BASE-LX wins over 1000BASE-T, as Linux tests it first.
        let m = sfp_media(identifier::SFP, eth::BASE_T_1000 | eth::BASE_LX_1000);
        assert_eq!(
            (m.media, m.sgmii_active),
            (MediaType::InternalSerdes, false)
        );
        let m = sfp_media(identifier::SFP, eth::BASE_CX_1000);
        assert_eq!((m.media, m.module_plugged), (MediaType::Unknown, true));
        let m = sfp_media(identifier::QSFP_PLUS, eth::BASE_SX_1000);
        assert_eq!((m.media, m.module_plugged), (MediaType::Unknown, false));
    }

    proptest! {
        /// Every SFP byte address encodes as Linux's macro does; the page
        /// bit is the address's bit 8.
        #[test]
        fn sfp_read_is_linux(o in any::<u16>()) {
            match sfp_read(o) {
                Some(c) => {
                    prop_assert!(o <= SFP_ADDR_MAX);
                    prop_assert_eq!(c.0, linux_sfp(o));
                    prop_assert_eq!(reply(c), Reply::Busy);
                }
                None => prop_assert!(o > SFP_ADDR_MAX),
            }
        }

        /// The words cover exactly the bytes asked for.
        #[test]
        fn eeprom_words_cover(offset in 0u16..600, len in 0u16..600) {
            match eeprom_words(offset, len) {
                Some((f, l)) => {
                    prop_assert!(f <= l && 2 * l + 1 < 512);
                    prop_assert!(2 * f <= offset && offset - 2 * f <= 1);
                    prop_assert!(2 * l + 2 > offset + len - 1 && 2 * l < offset + len);
                }
                None => prop_assert!(len == 0 || u32::from(offset) + u32::from(len) > 512),
            }
        }

        /// A recognised module is plugged; SGMII only with a medium.
        #[test]
        fn media_is_consistent(id in any::<u8>(), flags in any::<u8>()) {
            let m = sfp_media(id, flags);
            prop_assert!(!m.sgmii_active || m.media != MediaType::Unknown);
            prop_assert_eq!(m.module_plugged, id == identifier::SFP || id == identifier::SFF);
        }
    }
}
