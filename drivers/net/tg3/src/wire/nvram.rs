//! NVRAM: the strapped flash or EEPROM part (`tg3_get_*_nvram_info()`
//! decoding `NVRAM_CFG1`), Atmel's page-addressed buffered flash
//! translation (`tg3_nvram_phys_addr()`), the image layout's magic values,
//! and where the image keeps the MAC address (`tg3_get_device_address()`).

use crate::chip::NvramFamily;

/// `TG3_EEPROM_MAGIC`: a legacy (bootcode) image.
pub const TG3_EEPROM_MAGIC: u32 = 0x6699_55aa;
/// `TG3_EEPROM_MAGIC_FW`: a self-boot firmware image (masked by `_MSK`).
pub const TG3_EEPROM_MAGIC_FW: u32 = 0xa500_0000;
/// `TG3_EEPROM_MAGIC_FW_MSK`.
pub const TG3_EEPROM_MAGIC_FW_MSK: u32 = 0xff00_0000;
/// `TG3_EEPROM_MAGIC_HW`: a hardware self-boot image (masked by `_MSK`).
pub const TG3_EEPROM_MAGIC_HW: u32 = 0xabcd;
/// `TG3_EEPROM_MAGIC_HW_MSK`.
pub const TG3_EEPROM_MAGIC_HW_MSK: u32 = 0xffff;

/// `JEDEC_*` manufacturer ids.
#[allow(missing_docs)]
pub mod jedec {
    pub const ATMEL: u8 = 0x1f;
    pub const ST: u8 = 0x20;
    pub const SAIFUN: u8 = 0x4f;
    pub const SST: u8 = 0xbf;
    pub const MACRONIX: u8 = 0xc2;
}

/// `ATMEL_AT45DB0X1B_PAGE_POS`: the page number's bit position in a
/// physical Atmel buffered-flash address.
pub const ATMEL_AT45DB0X1B_PAGE_POS: u32 = 9;
/// `ATMEL_AT24C512_CHIP_SIZE`.
pub const ATMEL_AT24C512_CHIP_SIZE: u32 = 512 * 1024;
/// `ATMEL_AT24C02_CHIP_SIZE`.
pub const ATMEL_AT24C02_CHIP_SIZE: u32 = 2 * 1024;

const KB: u32 = 1024;

/// What `NVRAM_CFG1` says about the part (the `tg3_flag`s `NVRAM_BUFFERED`,
/// `FLASH`, `NO_NVRAM_ADDR_TRANS`, `PROTECTED_NVRAM`, `NO_NVRAM` and
/// `tp->nvram_jedecnum/pagesize/size`), and what the decoder still needs
/// the driver to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NvramInfo {
    /// `nvram_jedecnum` (0: unknown).
    pub jedec: u8,
    /// `nvram_pagesize` (0: unknown).
    pub pagesize: u32,
    /// `TG3_FLAG_NVRAM_BUFFERED`.
    pub buffered: bool,
    /// `TG3_FLAG_FLASH`.
    pub flash: bool,
    /// `TG3_FLAG_NO_NVRAM_ADDR_TRANS`.
    pub no_addr_trans: bool,
    /// `TG3_FLAG_PROTECTED_NVRAM` (TPM): do not toggle `NVRAM_ACCESS`.
    pub protected: bool,
    /// `TG3_FLAG_NO_NVRAM`: the strap names no part.
    pub no_nvram: bool,
    /// `nvram_size` when the strap fixes it (otherwise the driver sizes
    /// the part, `tg3_get_nvram_size()`).
    pub size: Option<u32>,
    /// Write `NVRAM_CFG1` back without `NVRAM_CFG1_COMPAT_BYPASS` (EEPROMs).
    pub clear_compat_bypass: bool,
    /// 5762 Macronix: the size is in `NVRAM_AUTOSENSE_STATUS`.
    pub autosense_size: bool,
    /// 5762: `NO_NVRAM` unless word 0 is a bootcode or firmware image.
    pub check_magic: bool,
}

const fn pagesize_5752(cfg1: u32) -> u32 {
    match cfg1 & 0x7000_0000 {
        0x0000_0000 => 256,
        0x1000_0000 => 512,
        0x2000_0000 => 1024,
        0x3000_0000 => 2048,
        0x4000_0000 => 4096,
        0x5000_0000 => 264,
        0x6000_0000 => 528,
        _ => 0,
    }
}

const fn translated(info: NvramInfo) -> NvramInfo {
    NvramInfo {
        no_addr_trans: info.pagesize != 264 && info.pagesize != 528,
        ..info
    }
}

const NONE: NvramInfo = NvramInfo {
    jedec: 0,
    pagesize: 0,
    buffered: false,
    flash: false,
    no_addr_trans: false,
    protected: false,
    no_nvram: false,
    size: None,
    clear_compat_bypass: false,
    autosense_size: false,
    check_magic: false,
};

const fn eeprom(pagesize: u32) -> NvramInfo {
    NvramInfo {
        jedec: jedec::ATMEL,
        buffered: true,
        pagesize,
        clear_compat_bypass: true,
        ..NONE
    }
}

const fn buffered_flash(jedec: u8) -> NvramInfo {
    NvramInfo {
        jedec,
        buffered: true,
        flash: true,
        ..NONE
    }
}

/// `tg3_get_*_nvram_info()` for `family`, from `NVRAM_CFG1`. `legacy_strap`
/// is "`ASIC_REV_5750` or `5780_CLASS`" (the parts whose legacy decoder
/// reads the vendor strap); `is_5762` selects the 5762 rows of the 5720
/// decoder.
#[must_use]
pub const fn decode(
    family: NvramFamily,
    cfg1: u32,
    legacy_strap: bool,
    is_5762: bool,
) -> NvramInfo {
    let v5752 = cfg1 & 0x03c0_0003; // NVRAM_CFG1_5752VENDOR_MASK
    match family {
        NvramFamily::Eeprom => NONE,
        NvramFamily::Legacy => {
            let flash = cfg1 & 0x1 != 0;
            let base = NvramInfo {
                flash,
                clear_compat_bypass: !flash,
                ..NONE
            };
            if !legacy_strap {
                return NvramInfo {
                    jedec: jedec::ATMEL,
                    pagesize: 264,
                    buffered: true,
                    ..base
                };
            }
            match cfg1 & 0x0300_0003 {
                0x0200_0003 => NvramInfo {
                    jedec: jedec::ATMEL,
                    pagesize: 264,
                    buffered: true,
                    ..base
                },
                0x0000_0003 => NvramInfo {
                    jedec: jedec::ATMEL,
                    pagesize: 256,
                    ..base
                },
                0x0200_0000 => NvramInfo {
                    jedec: jedec::ATMEL,
                    pagesize: ATMEL_AT24C512_CHIP_SIZE,
                    buffered: true,
                    ..base
                },
                0x0300_0001 => NvramInfo {
                    jedec: jedec::ST,
                    pagesize: 256,
                    buffered: true,
                    ..base
                },
                0x0100_0003 => NvramInfo {
                    jedec: jedec::SAIFUN,
                    pagesize: 256,
                    ..base
                },
                0x0000_0001 | 0x0200_0001 => NvramInfo {
                    jedec: jedec::SST,
                    pagesize: 4098,
                    ..base
                },
                _ => base,
            }
        }
        NvramFamily::N5752 => {
            let protected = cfg1 & (1 << 27) != 0;
            let mut i = match v5752 {
                0x0000_0000 | 0x0200_0000 => NvramInfo {
                    jedec: jedec::ATMEL,
                    buffered: true,
                    ..NONE
                },
                0x0200_0003 => buffered_flash(jedec::ATMEL),
                0x0240_0000..=0x0240_0002 => buffered_flash(jedec::ST),
                _ => NONE,
            };
            i.protected = protected;
            if i.flash {
                i.pagesize = pagesize_5752(cfg1);
            } else {
                i.pagesize = ATMEL_AT24C512_CHIP_SIZE;
                i.clear_compat_bypass = true;
            }
            i
        }
        NvramFamily::N5755 => {
            let protect = cfg1 & (1 << 27) != 0;
            let mut i = match v5752 {
                0x0340_0001 | 0x0200_0003 => NvramInfo {
                    pagesize: 264,
                    size: Some(if protect { 0x3e200 } else { 512 * KB }),
                    ..buffered_flash(jedec::ATMEL)
                },
                0x0340_0002 => NvramInfo {
                    pagesize: 264,
                    size: Some(if protect { 0x1f200 } else { 256 * KB }),
                    ..buffered_flash(jedec::ATMEL)
                },
                0x0340_0000 => NvramInfo {
                    pagesize: 264,
                    size: Some(if protect { 0x1f200 } else { 128 * KB }),
                    ..buffered_flash(jedec::ATMEL)
                },
                0x0240_0000 => NvramInfo {
                    pagesize: 256,
                    size: Some(if protect { 64 * KB } else { 128 * KB }),
                    ..buffered_flash(jedec::ST)
                },
                0x0240_0002 => NvramInfo {
                    pagesize: 256,
                    size: Some(if protect { 64 * KB } else { 256 * KB }),
                    ..buffered_flash(jedec::ST)
                },
                0x0240_0001 => NvramInfo {
                    pagesize: 256,
                    size: Some(if protect { 128 * KB } else { 512 * KB }),
                    ..buffered_flash(jedec::ST)
                },
                _ => NONE,
            };
            i.protected = protect;
            i
        }
        NvramFamily::N5787 => match v5752 {
            0x0300_0003 | 0x0300_0002 | 0x0300_0000 | 0x0200_0000 => {
                eeprom(ATMEL_AT24C512_CHIP_SIZE)
            }
            0x0200_0003 | 0x0340_0001 | 0x0340_0002 | 0x0340_0000 => NvramInfo {
                pagesize: 264,
                ..buffered_flash(jedec::ATMEL)
            },
            0x0240_0000..=0x0240_0002 => NvramInfo {
                pagesize: 256,
                ..buffered_flash(jedec::ST)
            },
            _ => NONE,
        },
        NvramFamily::N5761 => {
            let protect = cfg1 & (1 << 27) != 0;
            let (jedec, size) = match v5752 {
                0x0000_0003 | 0x0080_0003 => (jedec::ATMEL, 256 * KB),
                0x0000_0000 | 0x0080_0000 => (jedec::ATMEL, 512 * KB),
                0x0000_0002 | 0x0080_0002 => (jedec::ATMEL, 1024 * KB),
                0x0000_0001 | 0x0080_0001 => (jedec::ATMEL, 2048 * KB),
                0x0200_0001 | 0x0280_0001 => (jedec::ST, 256 * KB),
                0x0200_0000 | 0x0280_0000 => (jedec::ST, 512 * KB),
                0x0200_0002 | 0x0280_0002 => (jedec::ST, 1024 * KB),
                0x0200_0003 | 0x0280_0003 => (jedec::ST, 2048 * KB),
                _ => (0, 0),
            };
            if jedec == 0 {
                return NvramInfo {
                    protected: protect,
                    ..NONE
                };
            }
            NvramInfo {
                pagesize: 256,
                no_addr_trans: jedec == jedec::ATMEL,
                protected: protect,
                // A protected part's size is NVRAM_ADDR_LOCKOUT; the driver
                // sizes it.
                size: if protect { None } else { Some(size) },
                ..buffered_flash(jedec)
            }
        }
        NvramFamily::N5906 => eeprom(ATMEL_AT24C512_CHIP_SIZE),
        NvramFamily::N57780 => {
            let i = match v5752 {
                0x0300_0002 | 0x0200_0000 => return eeprom(ATMEL_AT24C512_CHIP_SIZE),
                0x0200_0003 | 0x0040_0000 | 0x0340_0000 => NvramInfo {
                    size: Some(128 * KB),
                    ..buffered_flash(jedec::ATMEL)
                },
                0x0040_0002 | 0x0340_0002 => NvramInfo {
                    size: Some(256 * KB),
                    ..buffered_flash(jedec::ATMEL)
                },
                0x0040_0001 | 0x0340_0001 => NvramInfo {
                    size: Some(512 * KB),
                    ..buffered_flash(jedec::ATMEL)
                },
                0x0240_0000 => NvramInfo {
                    size: Some(128 * KB),
                    ..buffered_flash(jedec::ST)
                },
                0x0240_0002 => NvramInfo {
                    size: Some(256 * KB),
                    ..buffered_flash(jedec::ST)
                },
                0x0240_0001 => NvramInfo {
                    size: Some(512 * KB),
                    ..buffered_flash(jedec::ST)
                },
                _ => {
                    return NvramInfo {
                        no_nvram: true,
                        ..NONE
                    };
                }
            };
            translated(NvramInfo {
                pagesize: pagesize_5752(cfg1),
                ..i
            })
        }
        NvramFamily::N5717 => {
            let i = match v5752 {
                0x0200_0001 | 0x0200_0003 => return eeprom(ATMEL_AT24C512_CHIP_SIZE),
                // MDB021D: sized by reading the part.
                0x0100_0003 => buffered_flash(jedec::ATMEL),
                0x0140_0002 | 0x0140_0003 => NvramInfo {
                    size: Some(256 * KB),
                    ..buffered_flash(jedec::ATMEL)
                },
                0x0100_0001 | 0x0140_0000 | 0x0140_0001 | 0x0340_0000 => NvramInfo {
                    size: Some(128 * KB),
                    ..buffered_flash(jedec::ATMEL)
                },
                // M_M25PE20 / M_M45PE20: sized by reading the part.
                0x0200_0002 | 0x0000_0003 => buffered_flash(jedec::ST),
                0x0240_0002 | 0x0240_0003 => NvramInfo {
                    size: Some(256 * KB),
                    ..buffered_flash(jedec::ST)
                },
                0x0200_0000 | 0x0240_0000 | 0x0000_0001 | 0x0240_0001 | 0x0340_0002
                | 0x0340_0001 => NvramInfo {
                    size: Some(128 * KB),
                    ..buffered_flash(jedec::ST)
                },
                _ => {
                    return NvramInfo {
                        no_nvram: true,
                        ..NONE
                    };
                }
            };
            translated(NvramInfo {
                pagesize: pagesize_5752(cfg1),
                ..i
            })
        }
        NvramFamily::N5720 => decode_5720(cfg1, is_5762),
    }
}

const fn decode_5720(cfg1: u32, is_5762: bool) -> NvramInfo {
    let mut pin = cfg1 & 0x03c0_0003;
    if is_5762 {
        if cfg1 & 0x03e0_0003 == 0 {
            return NvramInfo {
                no_nvram: true,
                ..NONE
            };
        }
        match pin {
            // FLASH_5762_MX25L_*: Macronix, sized by NVRAM_AUTOSENSE_STATUS.
            0x0080_0000 | 0x0080_0002 | 0x0080_0001 | 0x0080_0003 | 0x0380_0002 => {
                return NvramInfo {
                    jedec: jedec::MACRONIX,
                    pagesize: 4096,
                    buffered: true,
                    flash: true,
                    no_addr_trans: true,
                    autosense_size: true,
                    ..NONE
                };
            }
            0x0200_0001 => pin = 0x0000_0001, // FLASH_5762_EEPROM_HD
            0x0200_0003 => pin = 0x0000_0003, // FLASH_5762_EEPROM_LD
            0x0300_0002 => pin = 0x03c0_0001, // M_ST_M45PE20 -> ST_45USPT
            _ => {}
        }
    }
    let size_default = if is_5762 { None } else { Some(128 * KB) };
    let i = match pin {
        0x0000_0001 => return eeprom(ATMEL_AT24C512_CHIP_SIZE),
        0x0000_0003 => return eeprom(ATMEL_AT24C02_CHIP_SIZE),
        0x0100_0002 | 0x0180_0002 | 0x01c0_0002 => NvramInfo {
            size: Some(256 * KB),
            ..buffered_flash(jedec::ATMEL)
        },
        0x0100_0001 | 0x0180_0001 | 0x01c0_0001 => NvramInfo {
            size: Some(512 * KB),
            ..buffered_flash(jedec::ATMEL)
        },
        0x0100_0003 | 0x01c0_0003 => NvramInfo {
            size: Some(1024 * KB),
            ..buffered_flash(jedec::ATMEL)
        },
        0x0100_0000 | 0x0180_0000 | 0x01c0_0000 | 0x03c0_0000 => NvramInfo {
            size: size_default,
            ..buffered_flash(jedec::ATMEL)
        },
        0x0200_0002 | 0x0300_0002 | 0x0280_0002 | 0x02c0_0002 => NvramInfo {
            size: Some(256 * KB),
            ..buffered_flash(jedec::ST)
        },
        0x0200_0001 | 0x0300_0001 | 0x0280_0001 | 0x02c0_0001 => NvramInfo {
            size: Some(512 * KB),
            ..buffered_flash(jedec::ST)
        },
        0x0200_0003 | 0x0300_0003 | 0x0280_0003 | 0x02c0_0003 => NvramInfo {
            size: Some(1024 * KB),
            ..buffered_flash(jedec::ST)
        },
        0x0200_0000 | 0x0300_0000 | 0x0280_0000 | 0x02c0_0000 | 0x03c0_0002 | 0x03c0_0001 => {
            NvramInfo {
                size: size_default,
                ..buffered_flash(jedec::ST)
            }
        }
        _ => {
            return NvramInfo {
                no_nvram: true,
                ..NONE
            };
        }
    };
    translated(NvramInfo {
        pagesize: pagesize_5752(cfg1),
        check_magic: is_5762,
        ..i
    })
}

impl NvramInfo {
    /// Is the Atmel page translation in force (`tg3_nvram_phys_addr()`'s
    /// condition)?
    #[inline]
    #[must_use]
    pub const fn translates(&self) -> bool {
        self.buffered
            && self.flash
            && !self.no_addr_trans
            && self.jedec == jedec::ATMEL
            && self.pagesize != 0
    }

    /// `tg3_nvram_phys_addr()`: a byte offset in the image to the address
    /// the NVRAM interface takes (`(addr / pagesize) << 9 + addr % pagesize`
    /// for Atmel buffered flash with 264- or 528-byte pages).
    #[inline]
    #[must_use]
    pub const fn phys_addr(&self, addr: u32) -> u32 {
        if self.translates() {
            ((addr / self.pagesize) << ATMEL_AT45DB0X1B_PAGE_POS) + (addr % self.pagesize)
        } else {
            addr
        }
    }

    /// `tg3_nvram_logical_addr()`: the inverse.
    #[inline]
    #[must_use]
    pub const fn logical_addr(&self, addr: u32) -> u32 {
        if self.translates() {
            ((addr >> ATMEL_AT45DB0X1B_PAGE_POS) * self.pagesize)
                + (addr & ((1 << ATMEL_AT45DB0X1B_PAGE_POS) - 1))
        } else {
            addr
        }
    }
}

/// Is `magic` (word 0 of the part) an image `tg3_get_eeprom_size()` sizes?
#[inline]
#[must_use]
pub const fn is_image_magic(magic: u32) -> bool {
    magic == TG3_EEPROM_MAGIC
        || magic & TG3_EEPROM_MAGIC_FW_MSK == TG3_EEPROM_MAGIC_FW
        || magic & TG3_EEPROM_MAGIC_HW_MSK == TG3_EEPROM_MAGIC_HW
}

/// `tg3_get_nvram_size()` with a legacy image: word `0xf0`'s low 16 bits,
/// byte-swapped, are the size in KiB (0: 512 KiB).
#[inline]
#[must_use]
pub const fn legacy_size(word_f0: u32) -> u32 {
    if word_f0 == 0 {
        512 * KB
    } else {
        ((word_f0 as u16).swap_bytes() as u32) * KB
    }
}

/// `tg3_get_device_address()`'s NVRAM offset of the MAC address for a
/// 5717-class function (`0x7c`, `0xcc` for odd functions, `+0x18c` past
/// function 1), or another part (`0x7c`).
#[inline]
#[must_use]
pub const fn mac_offset(plus_5717: bool, pci_fn: u8) -> u32 {
    let mut off = 0x7c;
    if plus_5717 {
        if pci_fn & 1 != 0 {
            off = 0xcc;
        }
        if pci_fn > 1 {
            off += 0x18c;
        }
    }
    off
}

/// The address in the two big-endian NVRAM words at the MAC offset
/// (`memcpy(&addr[0], &be_hi + 2, 2); memcpy(&addr[2], &be_lo, 4)`).
/// `hi` and `lo` are the words as `NVRAM_RDDATA` returns them.
#[inline]
#[must_use]
pub const fn mac_from_nvram(hi: u32, lo: u32) -> [u8; 6] {
    let h = hi.to_be_bytes();
    let l = lo.to_be_bytes();
    [h[2], h[3], l[0], l[1], l[2], l[3]]
}

/// The address the bootcode left in the NIC SRAM mailbox, if its high word
/// carries the `0x484b` signature.
#[inline]
#[must_use]
pub const fn mac_from_mailbox(hi: u32, lo: u32) -> Option<[u8; 6]> {
    if hi >> 16 != crate::regs::sram::MAC_ADDR_SIG {
        return None;
    }
    let l = lo.to_be_bytes();
    Some([(hi >> 8) as u8, hi as u8, l[0], l[1], l[2], l[3]])
}

/// The address in `MAC_ADDR_0_HIGH`/`_LOW` (the last resort).
#[inline]
#[must_use]
pub const fn mac_from_regs(hi: u32, lo: u32) -> [u8; 6] {
    let l = lo.to_be_bytes();
    [(hi >> 8) as u8, hi as u8, l[0], l[1], l[2], l[3]]
}

/// `__tg3_set_one_mac_addr()`'s register words for `addr`.
#[inline]
#[must_use]
pub const fn mac_words(addr: &[u8; 6]) -> (u32, u32) {
    let high = ((addr[0] as u32) << 8) | addr[1] as u32;
    let low = u32::from_be_bytes([addr[2], addr[3], addr[4], addr[5]]);
    (high, low)
}

/// `__tg3_set_mac_addr()`'s transmit backoff seed: the byte sum masked by
/// `TX_BACKOFF_SEED_MASK`.
#[inline]
#[must_use]
pub const fn backoff_seed(addr: &[u8; 6]) -> u32 {
    let mut s = 0u32;
    let mut i = 0;
    while i < 6 {
        s += addr[i] as u32;
        i += 1;
    }
    s & 0x3ff
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;

    #[test]
    fn decoders() {
        // 5720 ST M45PE20 (A): 256 KiB, 256-byte pages, no translation.
        let i = decode(NvramFamily::N5720, 0x02c0_0002, false, false);
        assert_eq!(
            (i.jedec, i.size, i.pagesize, i.no_addr_trans),
            (jedec::ST, Some(256 * KB), 256, true)
        );
        // 5720 EEPROM (HD).
        let i = decode(NvramFamily::N5720, 0x0000_0001, false, false);
        assert!(i.clear_compat_bypass && i.buffered && !i.flash);
        // 5762 Macronix.
        let i = decode(NvramFamily::N5720, 0x0080_0000, false, true);
        assert!(i.autosense_size && i.no_addr_trans);
        // 5717 Atmel 45USPT with 264-byte pages translates.
        let i = decode(NvramFamily::N5717, 0x5340_0000, false, false);
        assert_eq!((i.pagesize, i.translates()), (264, true));
        assert_eq!(i.phys_addr(264), 1 << 9);
        // An unknown strap is no NVRAM.
        assert!(decode(NvramFamily::N5717, 0x0040_0000, false, false).no_nvram);
        // 5761 protected: size left to the driver.
        let i = decode(NvramFamily::N5761, 0x0800_0000, false, false);
        assert!(i.protected && i.size.is_none() && i.no_addr_trans);
        // Legacy non-5750: Atmel buffered flash, 264-byte pages.
        let i = decode(NvramFamily::Legacy, 0x1, false, false);
        assert!(i.flash && i.translates());
    }

    #[test]
    fn mac_sources() {
        assert_eq!(
            mac_from_nvram(0x0000_0010, 0x1800_0001),
            [0x00, 0x10, 0x18, 0x00, 0x00, 0x01]
        );
        assert_eq!(
            mac_from_mailbox(0x484b_0010, 0x1800_0001),
            Some([0x00, 0x10, 0x18, 0x00, 0x00, 0x01])
        );
        assert_eq!(mac_from_mailbox(0x0000_0010, 0x1800_0001), None);
        assert_eq!(mac_words(&[0, 0x10, 0x18, 1, 2, 3]), (0x0010, 0x1801_0203));
        assert_eq!(mac_offset(true, 0), 0x7c);
        assert_eq!(mac_offset(true, 1), 0xcc);
        assert_eq!(mac_offset(true, 2), 0x7c + 0x18c);
        assert_eq!(mac_offset(true, 3), 0xcc + 0x18c);
        assert_eq!(legacy_size(0x0002), 512 * KB);
        assert_eq!(legacy_size(0x0001), 256 * KB);
    }

    proptest! {
        /// `tg3_nvram_logical_addr()` inverts `tg3_nvram_phys_addr()`.
        #[test]
        fn translation_inverts(addr in 0u32..0x10_0000, page in prop::sample::select(vec![264u32])) {
            let i = NvramInfo { jedec: jedec::ATMEL, pagesize: page, buffered: true, flash: true, ..NONE };
            prop_assert_eq!(i.logical_addr(i.phys_addr(addr)), addr);
            prop_assert!(i.phys_addr(addr) & 0x1ff < page);
        }

        #[test]
        fn mac_words_round_trip(a: [u8; 6]) {
            let (h, l) = mac_words(&a);
            prop_assert_eq!(mac_from_regs(h, l), a);
            prop_assert_eq!(mac_from_mailbox(h | (0x484b << 16), l), Some(a));
        }

        /// Every strap decodes to a consistent record.
        #[test]
        fn decode_total(cfg1: u32, f in 0usize..9, legacy: bool, is_5762: bool) {
            let fam = [NvramFamily::Legacy, NvramFamily::N5752, NvramFamily::N5755, NvramFamily::N5787,
                NvramFamily::N5761, NvramFamily::N57780, NvramFamily::N5717, NvramFamily::N5720, NvramFamily::N5906][f];
            let i = decode(fam, cfg1, legacy, is_5762);
            if i.no_nvram { prop_assert!(!i.flash && !i.buffered); }
            // The 57780/5717/5720 decoders translate only 264/528-byte
            // pages; the older ones (Linux) whenever Atmel buffered flash.
            if i.translates() {
                prop_assert!(i.jedec == jedec::ATMEL && i.buffered && i.flash && i.pagesize != 0);
            }
        }
    }
}
