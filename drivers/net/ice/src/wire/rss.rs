//! RSS key and lookup table commands (Linux `ice_adminq_cmd.h`
//! `struct ice_aqc_get_set_rss_key`, `struct ice_aqc_get_set_rss_keys`,
//! `struct ice_aqc_get_set_rss_lut`, `enum ice_lut_type`/`_size`,
//! `enum ice_aqc_lut_flags`; `ice_common.c` `__ice_aq_get_set_rss_lut()`,
//! `__ice_aq_get_set_rss_key()`; `ice_lib.c` `ice_vsi_set_rss_params()`,
//! `ice_vsi_cfg_rss_lut_key()`; `ice_main.c` `ice_fill_rss_lut()`).
//!
//! The hash (Toeplitz over the key) picks a lookup table entry; the entry
//! is a queue index relative to the VSI. A PF VSI uses the PF's 2 KiB
//! table, a VF's a 64-entry VSI table, and 512-entry global tables can be
//! shared.

use crate::wire::aq::opc;
use libie::Desc;

/// `ICE_AQC_GET_SET_RSS_KEY_DATA_RSS_KEY_SIZE`.
pub const STANDARD_KEY_SIZE: usize = 0x28;
/// `ICE_AQC_GET_SET_RSS_KEY_DATA_HASH_KEY_SIZE`.
pub const EXTENDED_KEY_SIZE: usize = 0xC;
/// `ICE_GET_SET_RSS_KEY_EXTEND_KEY_SIZE`: the key buffer.
pub const KEY_SIZE: usize = STANDARD_KEY_SIZE + EXTENDED_KEY_SIZE;
/// `ICE_AQC_RSS_VSI_VALID`.
pub const VSI_VALID: u16 = 1 << 15;

/// `struct ice_aqc_get_set_rss_keys`: the Toeplitz key and the extended
/// hash key, as one 52-byte value.
pub type RssKey = [u8; KEY_SIZE];

/// `enum ice_lut_type` with the global table's index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LutType {
    /// `ICE_LUT_VSI`: 64 entries.
    Vsi,
    /// `ICE_LUT_PF`: 2048 entries.
    Pf,
    /// `ICE_LUT_GLOBAL` number `n` (0..16): 512 entries.
    Global(u8),
}

impl LutType {
    /// `ice_lut_type_to_size()`.
    #[must_use]
    pub const fn size(self) -> u16 {
        match self {
            Self::Vsi => 64,
            Self::Pf => 2048,
            Self::Global(_) => 512,
        }
    }
    /// `flags`: type, `ICE_AQC_LUT_GLOBAL_IDX` and `ice_lut_size_to_flag()`.
    #[must_use]
    pub const fn flags(self) -> u16 {
        match self {
            Self::Vsi => 0,
            Self::Pf => 1 | (1 << 3),
            Self::Global(n) => 2 | (((n & 0xF) as u16) << 4) | (1 << 2),
        }
    }
    /// From `flags` (models): `None` when the type or size bits are not
    /// one of Linux's combinations.
    #[must_use]
    pub const fn from_flags(f: u16) -> Option<Self> {
        match (f & 0x3, f & 0xC) {
            (0, 0) => Some(Self::Vsi),
            (1, 0x8) => Some(Self::Pf),
            (2, 0x4) => Some(Self::Global(((f >> 4) & 0xF) as u8)),
            _ => None,
        }
    }
}

/// The Set RSS LUT (`0x0B03`) command for VSI `vsi_num`.
#[must_use]
pub const fn set_lut(vsi_num: u16, ty: LutType) -> Desc {
    Desc::direct(opc::SET_RSS_LUT)
        .with_p16(0, vsi_num | VSI_VALID)
        .with_p16(2, ty.flags())
        .reads_buffer()
}

/// The Get RSS LUT (`0x0B05`) command.
#[must_use]
pub const fn get_lut(vsi_num: u16, ty: LutType) -> Desc {
    Desc::direct(opc::GET_RSS_LUT)
        .with_p16(0, vsi_num | VSI_VALID)
        .with_p16(2, ty.flags())
}

/// The Set RSS Key (`0x0B02`) command.
#[must_use]
pub const fn set_key(vsi_num: u16) -> Desc {
    Desc::direct(opc::SET_RSS_KEY)
        .with_p16(0, vsi_num | VSI_VALID)
        .reads_buffer()
}

/// The Get RSS Key (`0x0B04`) command.
#[must_use]
pub const fn get_key(vsi_num: u16) -> Desc {
    Desc::direct(opc::GET_RSS_KEY).with_p16(0, vsi_num | VSI_VALID)
}

/// The VSI number a command names, if `ICE_AQC_RSS_VSI_VALID` is set (models).
#[must_use]
pub const fn vsi_of(d: &Desc) -> Option<u16> {
    let v = d.p16(0);
    if v & VSI_VALID != 0 {
        Some(v & crate::wire::vsi::VSI_NUM_M)
    } else {
        None
    }
}

/// How many queues RSS spreads over (`ice_vsi_set_rss_params()` then
/// `ice_vsi_cfg_rss_lut_key()`): the request (0: every Rx queue, as
/// `netif_get_num_default_rss_queues()` bounds it), at most what one entry
/// can name (`BIT(rss_table_entry_width)`) and the VSI's Rx queues; at
/// least one.
#[must_use]
pub const fn rss_size(requested: u16, num_rxq: u16, entry_width: u32) -> u16 {
    // a table entry is a byte (`u8 *lut`)
    let max = if entry_width >= 8 {
        256
    } else {
        1u16 << entry_width
    };
    let want = if requested == 0 { num_rxq } else { requested };
    let mut n = if want < max { want } else { max };
    if n > num_rxq {
        n = num_rxq;
    }
    if n == 0 { 1 } else { n }
}

/// Entry `i` of the default table (`ice_fill_rss_lut()`): round-robin
/// (`ethtool_rxfh_indir_default()`), 0 with no queues.
#[inline]
#[must_use]
pub const fn default_lut_entry(i: usize, rss_size: u16) -> u8 {
    eth::rss::indir_default(i as u32, rss_size as u32) as u8
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layout_matches_linux() {
        let d = set_lut(5, LutType::Pf);
        assert_eq!((d.opcode, d.p16(0), d.p16(2)), (0x0B03, 0x8005, 0x9));
        assert_eq!(get_lut(5, LutType::Global(3)).p16(2), 0x36);
        assert_eq!(set_key(7).p16(0), 0x8007);
        assert_eq!(vsi_of(&set_key(7)), Some(7));
        assert_eq!(KEY_SIZE, 52);
    }

    #[test]
    fn default_table_is_round_robin() {
        let lut: [u8; 8] = core::array::from_fn(|i| default_lut_entry(i, 3));
        assert_eq!(lut, [0, 1, 2, 0, 1, 2, 0, 1]);
        assert_eq!(rss_size(0, 16, 6), 16);
        assert_eq!(rss_size(0, 128, 6), 64);
        assert_eq!(rss_size(4, 16, 6), 4);
        assert_eq!(rss_size(32, 8, 6), 8);
        assert_eq!(rss_size(0, 0, 6), 1);
    }

    proptest! {
        #[test]
        fn lut_flags_roundtrip(g in 0u8..16, t in 0u8..3) {
            let ty = [LutType::Vsi, LutType::Pf, LutType::Global(g)][usize::from(t)];
            prop_assert_eq!(LutType::from_flags(ty.flags()), Some(ty));
        }

        #[test]
        fn entries_name_rss_queues(req: u16, rxq in 1u16..2048, w in 0u32..10, i in 0usize..2048) {
            let n = rss_size(req, rxq, w);
            prop_assert!(n >= 1 && n <= rxq && u32::from(n) <= 1 << w && n <= 256);
            prop_assert!(u16::from(default_lut_entry(i, n)) < n);
        }
    }
}
