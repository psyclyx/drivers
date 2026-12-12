//! Buffer descriptors the host writes (`bnxt.h`: `struct tx_bd`,
//! `struct tx_bd_ext`, `struct rx_bd`, `TX_OPAQUE_*`, `bnxt_lhint_arr[]`).
//!
//! Every descriptor is 16 little-endian bytes. A send is either short BDs
//! only (no offloads: `bnxt_xmit_bd()`'s shape) or a long BD, which takes
//! two slots (`tx_bd` then `tx_bd_ext` with the offload flags), followed
//! by one short BD per further buffer (`bnxt_start_xmit()`'s shape). The
//! first BD's `opaque` comes back in the send's completion.

/// Bytes per descriptor (and per completion entry).
pub const BD_SIZE: usize = 16;
/// `log2(BD_SIZE)`.
pub const BD_SHIFT: u8 = 4;

/// `tx_bd_len_flags_type` bits.
pub mod tx {
    /// `TX_BD_TYPE_SHORT_TX_BD`.
    pub const TYPE_SHORT: u32 = 0x00;
    /// `TX_BD_TYPE_LONG_TX_BD`.
    pub const TYPE_LONG: u32 = 0x10;
    /// `TX_BD_TYPE` mask.
    pub const TYPE_MASK: u32 = 0x3f;
    /// `TX_BD_FLAGS_PACKET_END`.
    pub const PACKET_END: u32 = 1 << 6;
    /// `TX_BD_FLAGS_NO_CMPL`.
    pub const NO_CMPL: u32 = 1 << 7;
    /// `TX_BD_FLAGS_BD_CNT_SHIFT`.
    pub const BD_CNT_SHIFT: u32 = 8;
    /// `TX_BD_FLAGS_BD_CNT`.
    pub const BD_CNT_MASK: u32 = 0x1f << 8;
    /// `TX_BD_FLAGS_LHINT_SHIFT`.
    pub const LHINT_SHIFT: u32 = 13;
    /// `TX_BD_FLAGS_COAL_NOW`.
    pub const COAL_NOW: u32 = 1 << 15;
    /// `TX_BD_LEN_SHIFT`.
    pub const LEN_SHIFT: u32 = 16;

    /// `tx_bd_hsize_lflags` (`struct tx_bd_ext`): `TX_BD_FLAGS_TCP_UDP_CHKSUM`.
    pub const L_TCP_UDP_CHKSUM: u32 = 1 << 0;
    /// `TX_BD_FLAGS_IP_CKSUM`.
    pub const L_IP_CKSUM: u32 = 1 << 1;
    /// `TX_BD_FLAGS_NO_CRC`.
    pub const L_NO_CRC: u32 = 1 << 2;
    /// `TX_BD_CFA_META_KEY_VLAN`.
    pub const META_KEY_VLAN: u32 = 1 << 28;
}

/// `TX_MAX_BD_CNT`: the most BDs one send may use.
pub const TX_MAX_BD_CNT: usize = 32;

/// `bnxt_lhint_arr[len >> 9]`: the length hint, or `None` for a frame
/// too long to send (the array has 19 rows: Linux drops "oversize"
/// frames of 9728 bytes and up).
#[must_use]
pub const fn lhint(len: u32) -> Option<u32> {
    let h = match len >> 9 {
        0 => 0,
        1 => 1,
        2 | 3 => 2,
        4..=18 => 3,
        _ => return None,
    };
    Some(h << tx::LHINT_SHIFT)
}

/// `SET_TX_OPAQUE()`: ring 0 (each queue owns its completion ring), the
/// send's BD count and its first slot.
#[must_use]
pub const fn tx_opaque(idx: u16, bds: u8) -> u32 {
    ((bds as u32) << 16) | idx as u32
}

/// `TX_OPAQUE_IDX()`, `TX_OPAQUE_BDS()`.
#[must_use]
pub const fn split_tx_opaque(opaque: u32) -> (u16, u8) {
    ((opaque & 0xffff) as u16, ((opaque >> 16) & 0xff) as u8)
}

/// A short TX BD (or the first half of a long one): `flags` already
/// holds the type, count, hint and end bits; `len` is the buffer length.
#[must_use]
pub const fn tx_bd(flags: u32, len: u16, opaque: u32, addr: u64) -> [u8; BD_SIZE] {
    let w = ((len as u32) << tx::LEN_SHIFT | flags).to_le_bytes();
    let o = opaque.to_le_bytes();
    let a = addr.to_le_bytes();
    [
        w[0], w[1], w[2], w[3], o[0], o[1], o[2], o[3], a[0], a[1], a[2], a[3], a[4], a[5], a[6],
        a[7],
    ]
}

/// The second half of a long BD (`struct tx_bd_ext`, `bnxt_init_ext_bd()`).
#[must_use]
pub const fn tx_bd_ext(lflags: u32, mss: u32, cfa_action: u16, cfa_meta: u32) -> [u8; BD_SIZE] {
    let l = lflags.to_le_bytes();
    let m = mss.to_le_bytes();
    let c = ((cfa_action as u32) << 16).to_le_bytes();
    let t = cfa_meta.to_le_bytes();
    [
        l[0], l[1], l[2], l[3], m[0], m[1], m[2], m[3], c[0], c[1], c[2], c[3], t[0], t[1], t[2],
        t[3],
    ]
}

/// The `tx_bd_len_flags_type` of a send's first BD: `type` long or short,
/// `bds` in the count, the length hint of `pkt_len`, `PACKET_END` when it
/// is the only buffer. `None` for a frame too long.
#[must_use]
pub const fn first_flags(long: bool, bds: u8, pkt_len: u32, only: bool) -> Option<u32> {
    let Some(h) = lhint(pkt_len) else {
        return None;
    };
    let mut f = if long { tx::TYPE_LONG } else { tx::TYPE_SHORT };
    f |= ((bds as u32) << tx::BD_CNT_SHIFT) & tx::BD_CNT_MASK;
    f |= h;
    if only {
        f |= tx::PACKET_END;
    }
    Some(f)
}

/// Decoded `tx_bd_len_flags_type`, for a model.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxBdWord {
    /// Long (`true`) or short.
    pub long: bool,
    /// `PACKET_END`.
    pub end: bool,
    /// `NO_CMPL`.
    pub no_cmpl: bool,
    /// `BD_CNT`.
    pub bds: u8,
    /// Buffer length.
    pub len: u16,
}

impl TxBdWord {
    /// Decode the first word of a TX BD.
    #[must_use]
    pub const fn decode(w: u32) -> Self {
        Self {
            long: w & tx::TYPE_MASK == tx::TYPE_LONG,
            end: w & tx::PACKET_END != 0,
            no_cmpl: w & tx::NO_CMPL != 0,
            bds: ((w & tx::BD_CNT_MASK) >> tx::BD_CNT_SHIFT) as u8,
            len: (w >> tx::LEN_SHIFT) as u16,
        }
    }
}

/// `rx_bd_len_flags_type` bits.
pub mod rx {
    /// `RX_BD_TYPE_RX_PACKET_BD`.
    pub const TYPE_PACKET: u32 = 0x4;
    /// `RX_BD_TYPE_RX_AGG_BD`.
    pub const TYPE_AGG: u32 = 0x6;
    /// `RX_BD_FLAGS_SOP`.
    pub const SOP: u32 = 1 << 6;
    /// `RX_BD_FLAGS_EOP`.
    pub const EOP: u32 = 1 << 7;
    /// `RX_BD_LEN_SHIFT`.
    pub const LEN_SHIFT: u32 = 16;
}

/// An RX BD: a packet buffer (`bnxt_init_one_rx_ring_rxbd()`: type
/// `RX_PACKET_BD | EOP`) or an aggregation buffer (`RX_AGG_BD`), whose
/// `opaque` (the slot) comes back in its completion.
#[must_use]
pub const fn rx_bd(agg: bool, len: u16, opaque: u32, addr: u64) -> [u8; BD_SIZE] {
    let ty = if agg {
        rx::TYPE_AGG
    } else {
        rx::TYPE_PACKET | rx::EOP
    };
    tx_bd(ty, len, opaque, addr)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lhint_matches_bnxt_lhint_arr() {
        assert_eq!(lhint(60), Some(0));
        assert_eq!(lhint(511), Some(0));
        assert_eq!(lhint(512), Some(1 << 13));
        assert_eq!(lhint(1023), Some(1 << 13));
        assert_eq!(lhint(1024), Some(2 << 13));
        assert_eq!(lhint(2047), Some(2 << 13));
        assert_eq!(lhint(2048), Some(3 << 13));
        assert_eq!(lhint(4096), Some(3 << 13));
        assert_eq!(lhint(9727), Some(3 << 13));
        assert_eq!(lhint(9728), None);
    }

    #[test]
    fn a_long_first_bd_counts_its_extension() {
        let f = first_flags(true, 3, 1500, false).unwrap();
        let b = tx_bd(f, 1500, tx_opaque(7, 3), 0x1000);
        let w = TxBdWord::decode(u32::from_le_bytes(b[..4].try_into().unwrap()));
        assert!(w.long && !w.end && !w.no_cmpl);
        assert_eq!((w.bds, w.len), (3, 1500));
        assert_eq!(
            split_tx_opaque(u32::from_le_bytes(b[4..8].try_into().unwrap())),
            (7, 3)
        );
        assert_eq!(u64::from_le_bytes(b[8..].try_into().unwrap()), 0x1000);
    }

    #[test]
    fn rx_bd_type_and_flags() {
        let b = rx_bd(false, 2048, 5, 0x2000);
        assert_eq!(
            u32::from_le_bytes(b[..4].try_into().unwrap()),
            (2048 << 16) | 0x84
        );
        let a = rx_bd(true, 4096, 1, 0);
        assert_eq!(u32::from_le_bytes(a[..4].try_into().unwrap()) & 0xff, 6);
    }
}
