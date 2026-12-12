//! The e-fuse (Linux `efuse.c` `rtw_dump_logical_efuse_map()`, the chips'
//! `read_efuse` ops and `struct rtw88xx_efuse` layouts,
//! `rtw_chip_efuse_info_setup()`'s defaults).
//!
//! The physical map is a log of writes: each entry is a one- or two-byte
//! header naming a logical 8-byte block and which of its four words
//! follow, then those words. Later entries overwrite earlier ones; the log
//! ends at an `0xff` header (or the protected tail). [`logical_map`]
//! replays it into the logical map (`0xff` where nothing was written);
//! [`EfuseInfo::parse`] reads the fields the transport and the MAC above
//! it need from a chip's layout ([`EfuseLayout`]).
//!
//! ```text
//! | 7        5   4    0 | 7        4   3          0 | 15  8  7   0 |
//!   block[2:0]   0 1111   block[6:3]   word_en[3:0]   byte0  byte1
//! | header 1 (optional) |          header 2         |    word N    |
//! ```

/// Why the physical map does not replay.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EfuseError {
    /// A word runs past the usable physical map or lands past the logical
    /// map (`rtw_dump_logical_efuse_map()` returns `-EINVAL`).
    OutOfRange {
        /// Physical offset of the word.
        phy: u32,
        /// Logical offset it targets.
        log: u32,
    },
    /// A map buffer shorter than the chip's e-fuse.
    Buffer,
}

impl core::fmt::Display for EfuseError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::OutOfRange { phy, log } => {
                write!(
                    f,
                    "word at physical {phy:#x} targets logical {log:#x}, out of range"
                )
            }
            Self::Buffer => f.write_str("map buffer smaller than the e-fuse"),
        }
    }
}

/// `invalid_efuse_header()`.
#[inline]
#[must_use]
pub const fn invalid_header(h1: u8, h2: u8) -> bool {
    h1 == 0xff || (h1 & 0x1f == 0x0f && h2 == 0xff)
}

/// One decoded header: the logical block, which words follow (bit set =
/// absent, as in Linux), and the header's length.
#[inline]
#[must_use]
pub const fn header(h1: u8, h2: u8) -> (u8, u8, u32) {
    if h1 & 0x1f == 0x0f {
        // linux: get_efuse_blk_idx_2_byte()
        (((h2 & 0xf0) >> 1) | ((h1 >> 5) & 0x07), h2 & 0x0f, 2)
    } else {
        // linux: get_efuse_blk_idx_1_byte()
        ((h1 & 0xf0) >> 4, h1 & 0x0f, 1)
    }
}

/// `rtw_dump_logical_efuse_map()`: replay `phy[..usable]` into `log`
/// (which the caller filled with `0xff`). `usable` is `physical_size -
/// protect_size`. Returns the physical bytes consumed.
pub fn logical_map(phy: &[u8], usable: usize, log: &mut [u8]) -> Result<u32, EfuseError> {
    let usable = usable.min(phy.len()) as u32;
    let mut at = 0u32;
    while at < usable {
        let h1 = phy[at as usize];
        // Linux reads one byte past the usable map here; it is still in the
        // physical map (the protected tail), or 0xff beyond it.
        let h2 = phy.get(at as usize + 1).copied().unwrap_or(0xff);
        if invalid_header(h1, h2) {
            break;
        }
        let (blk, word_en, hlen) = header(h1, h2);
        at += hlen;
        for i in 0..4u32 {
            if word_en & (1 << i) != 0 {
                continue;
            }
            // linux: block_idx_to_logical_idx(); Linux tests `log_idx + 1 > logical_size`,
            // the same for its even sizes; `+ 2` keeps an odd-sized buffer in bounds.
            let l = (u32::from(blk) << 3) + (i << 1);
            if at + 1 > usable || l as usize + 2 > log.len() {
                return Err(EfuseError::OutOfRange { phy: at, log: l });
            }
            // `at + 1 <= usable <= phy.len()`, but the word's second byte may
            // be the first of the protected tail, as in Linux.
            log[l as usize] = phy[at as usize];
            log[l as usize + 1] = phy.get(at as usize + 1).copied().unwrap_or(0xff);
            at += 2;
        }
    }
    Ok(at)
}

/// Where a chip keeps the fields the transport reads (the `rtw8*_efuse`
/// structures' offsets).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EfuseLayout {
    /// The PCIe MAC address (`map->e.mac_addr`).
    pub mac_addr: u16,
    /// The thermal meter(s): one offset, or two averaged (RTL8822C's paths A and B).
    pub thermal: (u16, Option<u16>),
    /// PA/LNA type bytes at `0xbc`..`0xc0` (absent on RTL8822C).
    pub pa_lna: bool,
    /// `XCAP_MASK` applied to `xtal_k` (RTL8822C: 0x7f).
    pub xtal_mask: u8,
    /// The RFE option byte is read (RTL8723D forces 0).
    pub rfe: bool,
}

/// The common layout: `0xb8` channel plan .. `0xcc` country code (every
/// `rtw8*_efuse` shares it), with chip-specific tails.
pub mod off {
    /// `channel_plan`.
    pub const CHANNEL_PLAN: usize = 0xb8;
    /// `xtal_k`.
    pub const XTAL_K: usize = 0xb9;
    /// `pa_type`.
    pub const PA_TYPE: usize = 0xbc;
    /// `lna_type_2g[0]`.
    pub const LNA_TYPE_2G: usize = 0xbd;
    /// `lna_type_5g[0]`.
    pub const LNA_TYPE_5G: usize = 0xbf;
    /// `rf_board_option`.
    pub const RF_BOARD_OPTION: usize = 0xc1;
    /// `rf_bt_setting`.
    pub const RF_BT_SETTING: usize = 0xc3;
    /// `tx_bb_swing_setting_2g`.
    pub const TX_BB_SWING_2G: usize = 0xc6;
    /// `rfe_option`.
    pub const RFE_OPTION: usize = 0xca;
    /// `country_code`.
    pub const COUNTRY_CODE: usize = 0xcb;
}

/// What the e-fuse says, after `rtw_chip_efuse_info_setup()`'s defaults.
#[allow(clippy::struct_excessive_bools)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EfuseInfo {
    /// `efuse->addr` (all ones or zero: not programmed; the caller picks one).
    pub mac_addr: [u8; 6],
    /// `rfe_option`.
    pub rfe_option: u8,
    /// `rf_board_option` (`0xff` → 0).
    pub rf_board_option: u8,
    /// `crystal_cap` (`0xff` → 0).
    pub crystal_cap: u8,
    /// `channel_plan` (`0xff` → `0x7f`).
    pub channel_plan: u8,
    /// `country_code`.
    pub country_code: [u8; 2],
    /// `bt_setting`.
    pub bt_setting: u8,
    /// `regd` (`rf_board_option & 7`).
    pub regd: u8,
    /// `thermal_meter_k`.
    pub thermal_meter: u8,
    /// `pa_type_2g` (`0xff` → 0).
    pub pa_type_2g: u8,
    /// `pa_type_5g`.
    pub pa_type_5g: u8,
    /// `lna_type_2g`.
    pub lna_type_2g: u8,
    /// `lna_type_5g`.
    pub lna_type_5g: u8,
    /// `btcoex`: `(rf_board_option & 0xe0) == 0x20`.
    pub btcoex: bool,
    /// `share_ant`: `bt_setting & BIT(0)`.
    pub share_ant: bool,
    /// `ext_pa_2g`.
    pub ext_pa_2g: bool,
    /// `ext_lna_2g`.
    pub ext_lna_2g: bool,
}

impl EfuseInfo {
    /// Read the fields from a logical map laid out as `layout` says.
    /// `None` if the map is too short for the layout.
    #[must_use]
    pub fn parse(layout: &EfuseLayout, log: &[u8]) -> Option<Self> {
        let need = (usize::from(layout.mac_addr) + 6)
            .max(usize::from(layout.thermal.0) + 1)
            .max(layout.thermal.1.map_or(0, |t| usize::from(t) + 1))
            .max(off::COUNTRY_CODE + 2);
        if log.len() < need {
            return None;
        }
        let ff0 = |v: u8| if v == 0xff { 0 } else { v };
        let mut mac = [0u8; 6];
        mac.copy_from_slice(&log[usize::from(layout.mac_addr)..usize::from(layout.mac_addr) + 6]);
        let rf_board = log[off::RF_BOARD_OPTION];
        let thermal = match layout.thermal {
            (a, None) => log[usize::from(a)],
            // linux: rtw8822c_read_efuse(): (path_a + path_b) >> 1
            (a, Some(b)) => u8::midpoint(log[usize::from(a)], log[usize::from(b)]),
        };
        let (pa2, pa5, lna2, lna5) = if layout.pa_lna {
            (
                log[off::PA_TYPE],
                log[off::PA_TYPE],
                log[off::LNA_TYPE_2G],
                log[off::LNA_TYPE_5G],
            )
        } else {
            (0, 0, 0, 0)
        };
        let (pa2, pa5, lna2, lna5) = (ff0(pa2), ff0(pa5), ff0(lna2), ff0(lna5));
        let bt = log[off::RF_BT_SETTING];
        let rf_board_option = ff0(rf_board);
        Some(Self {
            mac_addr: mac,
            rfe_option: if layout.rfe { log[off::RFE_OPTION] } else { 0 },
            rf_board_option,
            crystal_cap: ff0(log[off::XTAL_K] & layout.xtal_mask),
            channel_plan: if log[off::CHANNEL_PLAN] == 0xff {
                0x7f
            } else {
                log[off::CHANNEL_PLAN]
            },
            country_code: [log[off::COUNTRY_CODE], log[off::COUNTRY_CODE + 1]],
            bt_setting: bt,
            // linux: efuse->regd = rf_board_option & 0x7, then 0xff → 0
            regd: rf_board & 0x7,
            thermal_meter: thermal,
            pa_type_2g: pa2,
            pa_type_5g: pa5,
            lna_type_2g: lna2,
            lna_type_5g: lna5,
            btcoex: rf_board_option & 0xe0 == 0x20,
            share_ant: bt & 1 != 0,
            ext_pa_2g: pa2 & (1 << 4) != 0,
            ext_lna_2g: lna2 & (1 << 3) != 0,
        })
    }

    /// Is the MAC address one a station may use (`is_valid_ether_addr()`)?
    #[must_use]
    pub fn mac_valid(&self) -> bool {
        self.mac_addr[0] & 1 == 0 && self.mac_addr != [0; 6]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    /// A direct model: a map from logical offset to the last byte written.
    fn model(phy: &[u8], usable: usize, log_len: usize) -> Option<Vec<u8>> {
        let mut log = std::vec![0xffu8; log_len];
        let mut at = 0usize;
        while at < usable {
            let h1 = phy[at];
            let h2 = if at + 1 < phy.len() {
                phy[at + 1]
            } else {
                0xff
            };
            if h1 == 0xff || (h1 & 0x1f == 0xf && h2 == 0xff) {
                break;
            }
            let (blk, en) = if h1 & 0x1f == 0xf {
                at += 2;
                (((h2 & 0xf0) >> 1) | ((h1 >> 5) & 7), h2 & 0xf)
            } else {
                at += 1;
                ((h1 & 0xf0) >> 4, h1 & 0xf)
            };
            for i in 0..4 {
                if en & (1 << i) != 0 {
                    continue;
                }
                let l = usize::from(blk) * 8 + i * 2;
                if at + 1 > usable || l + 2 > log_len {
                    return None;
                }
                log[l] = phy[at];
                log[l + 1] = if at + 1 < phy.len() {
                    phy[at + 1]
                } else {
                    0xff
                };
                at += 2;
            }
        }
        Some(log)
    }

    proptest! {
        #[test]
        fn replay_matches_the_model(phy in proptest::collection::vec(any::<u8>(), 1..200), cut in 0usize..200, log_len in 8usize..1100) {
            let usable = cut.min(phy.len());
            let mut log = std::vec![0xffu8; log_len];
            let r = logical_map(&phy, usable, &mut log);
            match model(&phy, usable, log_len) {
                Some(m) => { prop_assert!(r.is_ok()); prop_assert_eq!(log, m); }
                None => prop_assert!(r.is_err()),
            }
        }
    }

    #[test]
    fn one_and_two_byte_headers() {
        // Block 1 words 0 and 2 (1-byte header 0x1a: block 1, word_en 0b1010),
        // then block 0x15 word 3 (2-byte header).
        let phy = [
            0x1a, 0x11, 0x22, 0x33, 0x44, 0xaf, 0x27, 0x55, 0x66, 0xff, 0xff,
        ];
        let mut log = [0xffu8; 0x100];
        assert_eq!(logical_map(&phy, phy.len(), &mut log), Ok(9));
        assert_eq!(&log[8..14], &[0x11, 0x22, 0xff, 0xff, 0x33, 0x44]);
        assert_eq!(header(0xaf, 0x27), (0x15, 0x7, 2));
        assert_eq!(&log[0xae..0xb0], &[0x55, 0x66]);
        let mut small = [0xffu8; 16];
        assert!(logical_map(&phy, phy.len(), &mut small).is_err());
    }

    #[test]
    fn parses_fields_with_linux_defaults() {
        let mut log = [0xffu8; 768];
        log[0xd0..0xd6].copy_from_slice(&[0x00, 0xe0, 0x4c, 1, 2, 3]);
        log[off::RFE_OPTION] = 5;
        log[off::RF_BOARD_OPTION] = 0x21;
        log[0xba] = 30;
        let l = EfuseLayout {
            mac_addr: 0xd0,
            thermal: (0xba, None),
            pa_lna: true,
            xtal_mask: 0xff,
            rfe: true,
        };
        let i = EfuseInfo::parse(&l, &log).unwrap();
        assert!(i.mac_valid() && i.btcoex);
        assert_eq!(
            (
                i.rfe_option,
                i.regd,
                i.channel_plan,
                i.crystal_cap,
                i.thermal_meter
            ),
            (5, 1, 0x7f, 0, 30)
        );
        assert!(EfuseInfo::parse(&l, &log[..0xd0]).is_none());
    }
}
