//! Entries the device writes into completion and notification rings
//! (`bnxt.h`: `struct tx_cmp`, `struct rx_cmp`, `struct rx_cmp_ext`,
//! `struct rx_agg_cmp`, `struct nqe_cn`, `TX_CMP_VALID()`; `hsi.h`:
//! `struct hwrm_async_event_cmpl`).
//!
//! Every entry is 16 bytes with its valid bit in bit 0 of byte 8. An RX
//! completion takes two entries; its second holds the valid bit Linux
//! checks before reading either. The valid bit's sense flips each time
//! the device wraps the ring ([`is_valid`]), so a consumer that keeps a
//! raw (unwrapped) index needs no other state.

/// `CMP_TYPE` values.
pub mod cmp_type {
    /// `CMP_TYPE_TX_L2_CMP`.
    pub const TX_L2: u8 = 0;
    /// `CMP_TYPE_TX_L2_COAL_CMP`.
    pub const TX_L2_COAL: u8 = 2;
    /// `CMP_TYPE_TX_L2_PKT_TS_CMP`.
    pub const TX_L2_PKT_TS: u8 = 4;
    /// `CMP_TYPE_RX_L2_CMP`.
    pub const RX_L2: u8 = 17;
    /// `CMP_TYPE_RX_AGG_CMP`.
    pub const RX_AGG: u8 = 18;
    /// `CMP_TYPE_RX_L2_TPA_START_CMP`.
    pub const RX_L2_TPA_START: u8 = 19;
    /// `CMP_TYPE_RX_L2_TPA_END_CMP`.
    pub const RX_L2_TPA_END: u8 = 21;
    /// `CMP_TYPE_RX_TPA_AGG_CMP`.
    pub const RX_TPA_AGG: u8 = 22;
    /// `CMP_TYPE_RX_L2_V3_CMP`.
    pub const RX_L2_V3: u8 = 23;
    /// `CMP_TYPE_RX_L2_TPA_START_V3_CMP`.
    pub const RX_L2_TPA_START_V3: u8 = 25;
    /// `CMPL_BASE_TYPE_HWRM_DONE`.
    pub const HWRM_DONE: u8 = 0x20;
    /// `CMPL_BASE_TYPE_HWRM_FWD_REQ`.
    pub const HWRM_FWD_REQ: u8 = 0x22;
    /// `CMPL_BASE_TYPE_HWRM_ASYNC_EVENT`.
    pub const HWRM_ASYNC_EVENT: u8 = 0x2e;
    /// `NQ_CN_TYPE_CQ_NOTIFICATION`.
    pub const CQ_NOTIFICATION: u8 = 0x30;
}

/// Bytes per entry.
pub const ENTRY: usize = 16;
/// Offset of the byte holding the valid bit.
pub const V_BYTE: usize = 8;

/// Is the entry at raw consumer index `raw` of a ring of `size` (a power
/// of two) entries new? Linux `TX_CMP_VALID()`: the device sets V on its
/// even passes and clears it on odd ones, so V must equal "this is an
/// even pass" (`!(raw & size)`). A zeroed ring holds nothing on the
/// first pass.
#[inline(always)]
#[must_use]
pub const fn is_valid(v: bool, raw: u32, size: u32) -> bool {
    v == (raw & size == 0)
}

/// The V bit the device writes on its `n`th entry (a model's side of
/// [`is_valid`]).
#[inline(always)]
#[must_use]
pub const fn v_for(n: u32, size: u32) -> bool {
    n & size == 0
}

/// The entry type (`CMP_TYPE`, the low six bits of the first word).
#[inline(always)]
#[must_use]
pub const fn entry_type(e: &[u8; ENTRY]) -> u8 {
    e[0] & 0x3f
}

#[inline(always)]
const fn le32(e: &[u8; ENTRY], o: usize) -> u32 {
    u32::from_le_bytes([e[o], e[o + 1], e[o + 2], e[o + 3]])
}

/// A TX completion (`struct tx_cmp`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxCmpl {
    /// `CMP_TYPE_TX_L2_CMP` or `_COAL_CMP`.
    pub kind: u8,
    /// `tx_cmp_opaque`: the first BD's opaque.
    pub opaque: u32,
    /// `TX_CMP_FLAGS_ERROR`.
    pub error: bool,
    /// `tx_cmp_errors_v` without V: `BUFFER_ERROR` (bits 1..3) and the
    /// error flags.
    pub errors: u16,
    /// `sq_cons_idx` (coalesced completions).
    pub sq_cons_idx: u32,
}

impl TxCmpl {
    /// Decode.
    #[must_use]
    pub const fn decode(e: &[u8; ENTRY]) -> Self {
        let w0 = le32(e, 0);
        Self {
            kind: (w0 & 0x3f) as u8,
            opaque: le32(e, 4),
            error: w0 & (1 << 6) != 0,
            errors: ((le32(e, 8) >> 1) & 0x7f) as u16,
            sq_cons_idx: le32(e, 12) & 0x00ff_ffff,
        }
    }

    /// Encode with valid bit `v` (for a model).
    #[must_use]
    pub const fn encode(&self, v: bool) -> [u8; ENTRY] {
        let w0 = (self.kind as u32 & 0x3f) | if self.error { 1 << 6 } else { 0 };
        let w2 = ((self.errors as u32) << 1) | v as u32;
        words(w0, self.opaque, w2, self.sq_cons_idx)
    }
}

/// `rx_cmp_cfa_code_errors_v2` error bits (`RX_CMPL_ERRORS_*`).
pub mod rx_err {
    /// `BUFFER_ERROR_MASK` (bits 1..3 of the word).
    pub const BUFFER_MASK: u32 = 0x7 << 1;
    /// `IP_CS_ERROR`.
    pub const IP_CS: u32 = 1 << 4;
    /// `L4_CS_ERROR`.
    pub const L4_CS: u32 = 1 << 5;
    /// `T_IP_CS_ERROR`.
    pub const T_IP_CS: u32 = 1 << 6;
    /// `T_L4_CS_ERROR`.
    pub const T_L4_CS: u32 = 1 << 7;
    /// `CRC_ERROR`.
    pub const CRC: u32 = 1 << 8;
    /// `RX_CMP_L2_ERRORS`: errors that make Linux drop the frame.
    pub const L2: u32 = BUFFER_MASK | CRC;
}

/// `rx_cmp_flags2` bits.
pub mod rx_flags2 {
    /// `RX_CMP_FLAGS2_IP_CS_CALC`.
    pub const IP_CS_CALC: u32 = 0x1;
    /// `RX_CMP_FLAGS2_L4_CS_CALC`.
    pub const L4_CS_CALC: u32 = 0x2;
    /// `RX_CMP_FLAGS2_T_IP_CS_CALC`.
    pub const T_IP_CS_CALC: u32 = 0x4;
    /// `RX_CMP_FLAGS2_T_L4_CS_CALC`.
    pub const T_L4_CS_CALC: u32 = 0x8;
    /// `RX_CMP_FLAGS2_META_FORMAT_VLAN`.
    pub const META_FORMAT_VLAN: u32 = 0x10;
}

/// An L2 RX completion: both entries (`struct rx_cmp` + `struct rx_cmp_ext`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxCmpl {
    /// `RX_CMP_CMP_TYPE`.
    pub kind: u8,
    /// `RX_CMP_LEN`.
    pub len: u16,
    /// `RX_CMP_FLAGS_*` (bits 6..15 of the first word, unshifted).
    pub flags: u16,
    /// `rx_cmp_opaque`: the RX BD's opaque.
    pub opaque: u32,
    /// `RX_CMP_AGG_BUFS`: aggregation completions that follow.
    pub agg_bufs: u8,
    /// `RX_CMP_RSS_HASH_TYPE`.
    pub rss_hash_type: u8,
    /// `rx_cmp_rss_hash`.
    pub rss_hash: u32,
    /// `rx_cmp_flags2`.
    pub flags2: u32,
    /// `rx_cmp_meta_data`.
    pub meta: u32,
    /// `rx_cmp_cfa_code_errors_v2` without V.
    pub errors: u32,
}

impl RxCmpl {
    /// `RX_CMP_FLAGS_RSS_VALID`.
    pub const RSS_VALID: u16 = 1 << 10;

    /// Decode the two entries.
    #[must_use]
    pub const fn decode(a: &[u8; ENTRY], b: &[u8; ENTRY]) -> Self {
        let w0 = le32(a, 0);
        let misc = le32(a, 8);
        Self {
            kind: (w0 & 0x3f) as u8,
            len: (w0 >> 16) as u16,
            flags: (w0 & 0xffc0) as u16,
            opaque: le32(a, 4),
            agg_bufs: ((misc >> 1) & 0x1f) as u8,
            rss_hash_type: ((misc >> 9) & 0x7f) as u8,
            rss_hash: le32(a, 12),
            flags2: le32(b, 0),
            meta: le32(b, 4),
            errors: le32(b, 8) & !1,
        }
    }

    /// Encode with valid bit `v` in both entries (for a model).
    #[must_use]
    pub const fn encode(&self, v: bool) -> ([u8; ENTRY], [u8; ENTRY]) {
        let w0 =
            ((self.len as u32) << 16) | (self.flags as u32 & 0xffc0) | (self.kind as u32 & 0x3f);
        let misc = ((self.rss_hash_type as u32 & 0x7f) << 9)
            | ((self.agg_bufs as u32 & 0x1f) << 1)
            | v as u32;
        (
            words(w0, self.opaque, misc, self.rss_hash),
            words(self.flags2, self.meta, (self.errors & !1) | v as u32, 0),
        )
    }

    /// Would Linux drop it (`RX_CMP_L2_ERRORS`)?
    #[must_use]
    pub const fn is_l2_error(&self) -> bool {
        self.errors & rx_err::L2 != 0
    }

    /// The hardware verified the L4 checksum (`RX_CMP_L4_CS_OK()`).
    #[must_use]
    pub const fn l4_csum_ok(&self) -> bool {
        self.flags2 & (rx_flags2::L4_CS_CALC | rx_flags2::T_L4_CS_CALC) != 0
            && self.errors & (rx_err::L4_CS | rx_err::T_L4_CS) == 0
    }
}

/// An aggregation completion (`struct rx_agg_cmp`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AggCmpl {
    /// `RX_AGG_CMP_LEN`.
    pub len: u16,
    /// `rx_agg_cmp_opaque`: the AGG BD's opaque.
    pub opaque: u32,
}

impl AggCmpl {
    /// Decode.
    #[must_use]
    pub const fn decode(e: &[u8; ENTRY]) -> Self {
        Self {
            len: (le32(e, 0) >> 16) as u16,
            opaque: le32(e, 4),
        }
    }
    /// Encode with valid bit `v` (for a model).
    #[must_use]
    pub const fn encode(&self, v: bool) -> [u8; ENTRY] {
        words(
            ((self.len as u32) << 16) | cmp_type::RX_AGG as u32,
            self.opaque,
            v as u32,
            0,
        )
    }
}

/// A CQ notification on an NQ (`struct nqe_cn`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NqCn {
    /// `cq_handle_low | cq_handle_high << 32`: the handle the CQ was
    /// allocated with.
    pub handle: u64,
    /// `NQE_CN_TOGGLE()`: the CQ's toggle, echoed in its next arm on P7.
    pub toggle: u8,
}

impl NqCn {
    /// Decode.
    #[must_use]
    pub const fn decode(e: &[u8; ENTRY]) -> Self {
        Self {
            handle: le32(e, 4) as u64 | (le32(e, 12) as u64) << 32,
            toggle: (e[0] >> 6) & 0x3,
        }
    }
    /// Encode with valid bit `v` (for a model).
    #[must_use]
    pub const fn encode(&self, v: bool) -> [u8; ENTRY] {
        words(
            cmp_type::CQ_NOTIFICATION as u32 | ((self.toggle as u32 & 3) << 6),
            self.handle as u32,
            v as u32,
            (self.handle >> 32) as u32,
        )
    }
}

/// A firmware async event (`struct hwrm_async_event_cmpl`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AsyncCmpl {
    /// `event_id`.
    pub event_id: u16,
    /// `event_data1`.
    pub data1: u32,
    /// `event_data2`.
    pub data2: u32,
    /// `timestamp_lo` (RESET_NOTIFY: minimum wait, deciseconds).
    pub timestamp_lo: u8,
    /// `timestamp_hi` (RESET_NOTIFY: maximum wait, deciseconds).
    pub timestamp_hi: u16,
}

impl AsyncCmpl {
    /// Decode.
    #[must_use]
    pub const fn decode(e: &[u8; ENTRY]) -> Self {
        Self {
            event_id: u16::from_le_bytes([e[2], e[3]]),
            data2: le32(e, 4),
            timestamp_lo: e[9],
            timestamp_hi: u16::from_le_bytes([e[10], e[11]]),
            data1: le32(e, 12),
        }
    }
    /// Encode with valid bit `v` (for a model).
    #[must_use]
    pub const fn encode(&self, v: bool) -> [u8; ENTRY] {
        let id = self.event_id.to_le_bytes();
        let d2 = self.data2.to_le_bytes();
        let th = self.timestamp_hi.to_le_bytes();
        let d1 = self.data1.to_le_bytes();
        [
            cmp_type::HWRM_ASYNC_EVENT,
            0,
            id[0],
            id[1],
            d2[0],
            d2[1],
            d2[2],
            d2[3],
            v as u8,
            self.timestamp_lo,
            th[0],
            th[1],
            d1[0],
            d1[1],
            d1[2],
            d1[3],
        ]
    }
}

const fn words(a: u32, b: u32, c: u32, d: u32) -> [u8; ENTRY] {
    let (a, b, c, d) = (
        a.to_le_bytes(),
        b.to_le_bytes(),
        c.to_le_bytes(),
        d.to_le_bytes(),
    );
    [
        a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3], c[0], c[1], c[2], c[3], d[0], d[1], d[2],
        d[3],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn valid_bit_flips_each_pass() {
        // A zeroed ring of 4: nothing valid on pass 0.
        for raw in 0..4 {
            assert!(!is_valid(false, raw, 4));
            assert!(is_valid(v_for(raw, 4), raw, 4));
        }
        // Pass 1: entries from pass 0 (V set) are stale.
        for raw in 4..8 {
            assert!(!is_valid(true, raw, 4));
            assert!(is_valid(v_for(raw, 4), raw, 4));
        }
    }

    proptest! {
        #[test]
        fn tx_roundtrip(kind in prop_oneof![Just(0u8), Just(2u8)], opaque: u32, error: bool,
                        errors in 0u16..0x80, cons in 0u32..0x100_0000, v: bool) {
            let c = TxCmpl { kind, opaque, error, errors, sq_cons_idx: cons };
            let e = c.encode(v);
            prop_assert_eq!(TxCmpl::decode(&e), c);
            prop_assert_eq!(e[V_BYTE] & 1 != 0, v);
            prop_assert_eq!(entry_type(&e), kind);
        }

        #[test]
        fn rx_roundtrip(len: u16, flags in 0u16..0x400, opaque: u32, agg in 0u8..32,
                        ht in 0u8..0x80, hash: u32, f2: u32, meta: u32, err: u32, v: bool) {
            let c = RxCmpl { kind: cmp_type::RX_L2, len, flags: flags << 6, opaque, agg_bufs: agg,
                rss_hash_type: ht, rss_hash: hash, flags2: f2, meta, errors: err & !1 };
            let (a, b) = c.encode(v);
            prop_assert_eq!(RxCmpl::decode(&a, &b), c);
            prop_assert_eq!(b[V_BYTE] & 1 != 0, v);
        }

        #[test]
        fn async_and_nq_roundtrip(id: u16, d1: u32, d2: u32, lo: u8, hi: u16, h: u64, t in 0u8..4, v: bool) {
            let a = AsyncCmpl { event_id: id, data1: d1, data2: d2, timestamp_lo: lo, timestamp_hi: hi };
            let e = a.encode(v);
            prop_assert_eq!(AsyncCmpl::decode(&e), a);
            prop_assert_eq!(entry_type(&e), cmp_type::HWRM_ASYNC_EVENT);
            let n = NqCn { handle: h, toggle: t };
            let e = n.encode(v);
            prop_assert_eq!(NqCn::decode(&e), n);
            prop_assert_eq!(entry_type(&e), cmp_type::CQ_NOTIFICATION);
            prop_assert_eq!(e[V_BYTE] & 1 != 0, v);
        }

        #[test]
        fn validity_against_a_device_model(log in 1u32..12, n in 0u32..100_000) {
            // The device's nth write lands at n mod size with v_for(n); the
            // consumer at raw n accepts it and rejects what the slot held
            // one pass earlier (or the zeroed memory before any pass).
            let size = 1u32 << log;
            prop_assert!(is_valid(v_for(n, size), n, size));
            let stale = if n >= size { v_for(n - size, size) } else { false };
            prop_assert!(!is_valid(stale, n, size));
        }
    }
}
