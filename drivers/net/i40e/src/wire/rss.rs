//! Receive-side scaling: the hash key and lookup table as the PF
//! registers and the X722 Admin Queue commands carry them, the hash-enable
//! word, and the Rx-control register commands (Linux `i40e_adminq_cmd.h`:
//! `struct i40e_aqc_get_set_rss_key`, `i40e_aqc_get_set_rss_key_data`,
//! `i40e_aqc_get_set_rss_lut`, `i40e_aqc_rx_ctl_reg_read_write`;
//! `i40e_common.c`: `i40e_aq_get_set_rss_key()`, `i40e_aq_get_set_rss_lut()`,
//! `i40e_aq_rx_ctl_read_register()`, `i40e_aq_rx_ctl_write_register()`;
//! `i40e_main.c`: `i40e_fill_rss_lut()`, `i40e_sw_init()`'s RSS sizes;
//! `i40e_txrx.h`: `I40E_DEFAULT_RSS_HASHCFG(_EXPANDED)`).
//!
//! ```text
//! set_rss_key (0x0B02), indirect, 52-byte buffer (40 standard + 12 extended):
//!   params 0 vsi_id u16 (id | VSI_VALID)
//! set_rss_lut (0x0B03), indirect, one byte per entry:
//!   params 0 vsi_id u16 (id | VSI_VALID)  2 flags u16 (TABLE_TYPE: 1 = PF, 0 = VSI)
//! rx_ctl_reg_read (0x0206) / rx_ctl_reg_write (0x0207), direct:
//!   params 4 address u32  12 value u32
//! ```

use super::aq::{Desc, opc};

/// `I40E_PFQF_HKEY_MAX_INDEX`: the key is 13 dwords.
pub const HKEY_DWORDS: usize = 13;
/// `I40E_HKEY_ARRAY_SIZE`: key bytes (and `sizeof(struct
/// i40e_aqc_get_set_rss_key_data)`).
pub const HKEY_ARRAY_SIZE: usize = HKEY_DWORDS * 4;
/// `I40E_PFQF_HLUT_MAX_INDEX + 1`: the PF table is 128 dwords.
pub const HLUT_DWORDS: usize = 128;
/// `I40E_HLUT_ARRAY_SIZE`: the PF table's entries (one byte each).
pub const HLUT_ARRAY_SIZE: usize = HLUT_DWORDS * 4;
/// `I40E_PFQF_CTL_0_HASHLUTSIZE_512`'s table size; without it the table
/// is 128 entries.
pub const LUT_512: u32 = 512;

/// `I40E_AQC_SET_RSS_KEY_VSI_VALID` (and `_LUT_`).
pub const RSS_VSI_VALID: u16 = 1 << 15;
/// `I40E_AQC_SET_RSS_KEY_VSI_ID_MASK` (and `_LUT_`).
pub const RSS_VSI_ID_MASK: u16 = 0x3FF;
/// `I40E_AQC_SET_RSS_LUT_TABLE_TYPE_PF`.
pub const LUT_TABLE_TYPE_PF: u16 = 1;
/// `I40E_AQC_SET_RSS_LUT_TABLE_TYPE_VSI`.
pub const LUT_TABLE_TYPE_VSI: u16 = 0;

/// `i40e_aq_set_rss_key()` for VSI number `vsi_id`: a 52-byte buffer,
/// `BUF | RD`.
#[inline]
#[must_use]
pub const fn set_rss_key(vsi_id: u16) -> Desc {
    Desc::indirect(opc::SET_RSS_KEY, HKEY_ARRAY_SIZE as u16, true)
        .with16(0, (vsi_id & RSS_VSI_ID_MASK) | RSS_VSI_VALID)
}

/// `i40e_aq_set_rss_lut()` for VSI number `vsi_id`, the PF table
/// (`pf_lut`, the main VSI) or the VSI's own, `len` entries. Linux sets
/// `BUF | RD` without `LB` whatever the length; so does this.
#[inline]
#[must_use]
pub const fn set_rss_lut(vsi_id: u16, pf_lut: bool, len: u16) -> Desc {
    let mut d = Desc::direct(opc::SET_RSS_LUT)
        .with16(0, (vsi_id & RSS_VSI_ID_MASK) | RSS_VSI_VALID)
        .with16(
            2,
            if pf_lut {
                LUT_TABLE_TYPE_PF
            } else {
                LUT_TABLE_TYPE_VSI
            },
        );
    d.flags.0 |= (1 << 12) | (1 << 10);
    d.datalen = len;
    d
}

/// A `set_rss_key`/`set_rss_lut` descriptor's VSI number (`None` without
/// `VSI_VALID`).
#[inline]
#[must_use]
pub const fn rss_vsi(d: &Desc) -> Option<u16> {
    let v = d.p16(0);
    if v & RSS_VSI_VALID != 0 {
        Some(v & RSS_VSI_ID_MASK)
    } else {
        None
    }
}

/// A `set_rss_lut` descriptor names the PF table.
#[inline]
#[must_use]
pub const fn lut_is_pf(d: &Desc) -> bool {
    d.p16(2) & 1 == LUT_TABLE_TYPE_PF
}

/// `i40e_aq_rx_ctl_read_register()`.
#[inline]
#[must_use]
pub const fn rx_ctl_reg_read(addr: u32) -> Desc {
    Desc::direct(opc::RX_CTL_REG_READ).with32(4, addr)
}

/// `i40e_aq_rx_ctl_write_register()`.
#[inline]
#[must_use]
pub const fn rx_ctl_reg_write(addr: u32, value: u32) -> Desc {
    Desc::direct(opc::RX_CTL_REG_WRITE)
        .with32(4, addr)
        .with32(12, value)
}

/// An Rx-control command's register address.
#[inline]
#[must_use]
pub const fn rx_ctl_addr(d: &Desc) -> u32 {
    d.p32(4)
}

/// An Rx-control command's value (the write's, or the read's answer).
#[inline]
#[must_use]
pub const fn rx_ctl_value(d: &Desc) -> u32 {
    d.p32(12)
}

/// `enum libie_filter_pctype` (`include/linux/net/intel/libie/pctype.h`):
/// the bit positions of `PFQF_HENA`.
pub mod pctype {
    /// `NONF_UNICAST_IPV4_UDP`.
    pub const NONF_UNICAST_IPV4_UDP: u32 = 29;
    /// `NONF_MULTICAST_IPV4_UDP`.
    pub const NONF_MULTICAST_IPV4_UDP: u32 = 30;
    /// `NONF_IPV4_UDP`.
    pub const NONF_IPV4_UDP: u32 = 31;
    /// `NONF_IPV4_TCP_SYN_NO_ACK`.
    pub const NONF_IPV4_TCP_SYN_NO_ACK: u32 = 32;
    /// `NONF_IPV4_TCP`.
    pub const NONF_IPV4_TCP: u32 = 33;
    /// `NONF_IPV4_SCTP`.
    pub const NONF_IPV4_SCTP: u32 = 34;
    /// `NONF_IPV4_OTHER`.
    pub const NONF_IPV4_OTHER: u32 = 35;
    /// `FRAG_IPV4`.
    pub const FRAG_IPV4: u32 = 36;
    /// `NONF_UNICAST_IPV6_UDP`.
    pub const NONF_UNICAST_IPV6_UDP: u32 = 39;
    /// `NONF_MULTICAST_IPV6_UDP`.
    pub const NONF_MULTICAST_IPV6_UDP: u32 = 40;
    /// `NONF_IPV6_UDP`.
    pub const NONF_IPV6_UDP: u32 = 41;
    /// `NONF_IPV6_TCP_SYN_NO_ACK`.
    pub const NONF_IPV6_TCP_SYN_NO_ACK: u32 = 42;
    /// `NONF_IPV6_TCP`.
    pub const NONF_IPV6_TCP: u32 = 43;
    /// `NONF_IPV6_SCTP`.
    pub const NONF_IPV6_SCTP: u32 = 44;
    /// `NONF_IPV6_OTHER`.
    pub const NONF_IPV6_OTHER: u32 = 45;
    /// `FRAG_IPV6`.
    pub const FRAG_IPV6: u32 = 46;
    /// `L2_PAYLOAD`.
    pub const L2_PAYLOAD: u32 = 63;
}

const fn bits(list: &[u32]) -> u64 {
    let mut v = 0u64;
    let mut i = 0;
    while i < list.len() {
        v |= 1 << list[i];
        i += 1;
    }
    v
}

/// `I40E_DEFAULT_RSS_HASHCFG`: TCP/UDP/SCTP/other over IPv4 and IPv6,
/// fragments, L2 payload.
pub const DEFAULT_RSS_HASHCFG: u64 = {
    bits(&[
        pctype::NONF_IPV4_UDP,
        pctype::NONF_IPV4_SCTP,
        pctype::NONF_IPV4_TCP,
        pctype::NONF_IPV4_OTHER,
        pctype::FRAG_IPV4,
        pctype::NONF_IPV6_UDP,
        pctype::NONF_IPV6_TCP,
        pctype::NONF_IPV6_SCTP,
        pctype::NONF_IPV6_OTHER,
        pctype::FRAG_IPV6,
        pctype::L2_PAYLOAD,
    ])
};

/// `I40E_DEFAULT_RSS_HASHCFG_EXPANDED`: plus SYN-without-ACK and the
/// unicast/multicast UDP types (X722's `MULTI_TCP_UDP_RSS_PCTYPE`).
pub const DEFAULT_RSS_HASHCFG_EXPANDED: u64 = DEFAULT_RSS_HASHCFG | {
    bits(&[
        pctype::NONF_IPV4_TCP_SYN_NO_ACK,
        pctype::NONF_UNICAST_IPV4_UDP,
        pctype::NONF_MULTICAST_IPV4_UDP,
        pctype::NONF_IPV6_TCP_SYN_NO_ACK,
        pctype::NONF_UNICAST_IPV6_UDP,
        pctype::NONF_MULTICAST_IPV6_UDP,
    ])
};

/// `i40e_pf_get_default_rss_hashcfg()`.
#[inline]
#[must_use]
pub const fn default_hashcfg(multi_tcp_udp_pctype: bool) -> u64 {
    if multi_tcp_udp_pctype {
        DEFAULT_RSS_HASHCFG_EXPANDED
    } else {
        DEFAULT_RSS_HASHCFG
    }
}

/// `i40e_fill_rss_lut()`'s entry `i` for `rss_size` queues: `i %
/// rss_size`, stored as a byte. `rss_size` must not be 0 (Linux refuses it
/// before filling).
#[inline]
#[must_use]
pub const fn fill_rss_lut(i: u16, rss_size: u16) -> u8 {
    (i % rss_size) as u8
}

/// The RSS queue count of the main VSI: `i40e_sw_init()`'s `rss_size_max`
/// (`BIT(rss_table_entry_width)`, at most `num_tx_qp`, at most the next
/// power of two of the CPU count) and `alloc_rss_size`, then
/// `i40e_pf_config_rss()`'s `min(alloc_rss_size, num_queue_pairs)`. The
/// CPU count is the VSI's queue pairs (one per vector, as Linux sizes
/// `num_lan_msix`). 0 when there is nothing to spread over.
#[inline]
#[must_use]
pub const fn rss_size(entry_width: u32, num_tx_qp: u32, queue_pairs: u16) -> u16 {
    let width_max = if entry_width >= 16 {
        u32::MAX
    } else {
        1u32 << entry_width
    };
    let qp = queue_pairs as u32;
    let pow = qp.next_power_of_two();
    let mut max = width_max;
    if num_tx_qp < max {
        max = num_tx_qp;
    }
    if pow < max {
        max = pow;
    }
    let alloc = if max < qp { max } else { qp };
    let n = if alloc < qp { alloc } else { qp };
    n as u16
}

/// The little-endian dword `i` of a byte string (`(u32 *)seed` /
/// `(u32 *)lut` in `i40e_config_rss_reg()`); bytes past the end read 0.
#[inline]
#[must_use]
pub fn le_dword(bytes: &[u8], i: usize) -> u32 {
    let b = |k: usize| bytes.get(4 * i + k).copied().unwrap_or(0);
    u32::from_le_bytes([b(0), b(1), b(2), b(3)])
}

/// `PFQF_CTL_0` after `i40e_pf_config_rss()`'s table-size choice: the
/// `HASHLUTSIZE` bit set for a 512-entry table, cleared otherwise.
#[inline]
#[must_use]
pub const fn ctl0_lut_size(ctl0: u32, table_size: u32) -> u32 {
    if table_size == LUT_512 {
        ctl0 | (1 << 16)
    } else {
        ctl0 & !(1 << 16)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::aq::Flags;
    use proptest::prelude::*;

    #[test]
    fn descriptors_match_linux() {
        let d = set_rss_key(3);
        assert_eq!((d.opcode, d.datalen, d.p16(0)), (0x0B02, 52, 0x8003));
        assert!(d.flags.is_set(Flags::BUF) && d.flags.is_set(Flags::RD));
        let d = set_rss_lut(3, true, 512);
        assert_eq!(
            (d.opcode, d.datalen, d.p16(0), d.p16(2)),
            (0x0B03, 512, 0x8003, 1)
        );
        assert!(!d.flags.is_set(Flags::LB) && d.flags.is_set(Flags::SI));
        assert!(lut_is_pf(&d) && rss_vsi(&d) == Some(3));
        let d = rx_ctl_reg_write(0x0024_5900, 0xDEAD_BEEF);
        assert_eq!(
            (d.opcode, rx_ctl_addr(&d), rx_ctl_value(&d)),
            (0x0207, 0x0024_5900, 0xDEAD_BEEF)
        );
        assert_eq!(rx_ctl_reg_read(0x001C_0AC0).opcode, 0x0206);
    }

    #[test]
    fn hash_configs_match_linux() {
        assert_eq!(DEFAULT_RSS_HASHCFG, 0x8000_7A1E_8000_0000);
        assert_eq!(DEFAULT_RSS_HASHCFG_EXPANDED, 0x8000_7F9F_E000_0000);
        assert_eq!(default_hashcfg(false), DEFAULT_RSS_HASHCFG);
    }

    #[test]
    fn sizes_follow_i40e_sw_init() {
        // XL710: 512-entry table, 6-bit entries, 64 queues.
        assert_eq!(rss_size(6, 64, 1), 1);
        assert_eq!(rss_size(6, 64, 4), 4);
        assert_eq!(rss_size(6, 64, 48), 48);
        assert_eq!(rss_size(2, 64, 8), 4);
        assert_eq!(rss_size(6, 3, 8), 3);
        assert_eq!(ctl0_lut_size(0x10, 512), 0x0001_0010);
        assert_eq!(ctl0_lut_size(0x0001_0010, 128), 0x10);
    }

    proptest! {
        #[test]
        fn the_default_lut_spreads_round_robin(size in 1u16..=256, i in 0u16..512) {
            let e = fill_rss_lut(i, size);
            prop_assert!(u16::from(e) < size);
            prop_assert_eq!(u32::from(e), eth::rss::indir_default(u32::from(i), u32::from(size)));
        }

        #[test]
        fn rss_size_is_bounded(w in 0u32..20, tx in 0u32..2048, qp in 1u16..=64) {
            let n = rss_size(w, tx, qp);
            prop_assert!(n <= qp);
            prop_assert!(u32::from(n) <= tx);
            if w < 16 { prop_assert!(u32::from(n) <= 1 << w); }
            prop_assert!(n == qp || u32::from(n) == tx || (w < 16 && u32::from(n) == 1 << w));
        }

        #[test]
        fn dwords_are_little_endian(bytes in prop::collection::vec(any::<u8>(), 0..64), i in 0usize..20) {
            let d = le_dword(&bytes, i);
            for k in 0..4 {
                prop_assert_eq!((d >> (8 * k)) as u8, bytes.get(4 * i + k).copied().unwrap_or(0));
            }
        }

        #[test]
        fn rx_ctl_round_trips(a in any::<u32>(), v in any::<u32>()) {
            let d = rx_ctl_reg_write(a, v);
            prop_assert_eq!((rx_ctl_addr(&d), rx_ctl_value(&d)), (a, v));
        }
    }
}
