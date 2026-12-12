//! The packed queue contexts (Linux `ice_common.c` `ice_rlan_ctx_fields[]`,
//! `ice_tlan_ctx_fields[]` through `pack_fields()` with
//! `QUIRK_LITTLE_ENDIAN | QUIRK_LSW32_IS_FIRST`; `ice_lan_tx_rx.h`
//! `struct ice_rlan_ctx`, `struct ice_tlan_ctx`).
//!
//! A context is a little-endian bit string: field `f` of width `w` at
//! least-significant bit `lsb` occupies bits `lsb..lsb + w`, bit `n` being
//! bit `n % 8` of byte `n / 8`. The Rx context (32 bytes) is written to
//! the eight `QRX_CONTEXT(i, q)` dwords; the Tx context (22 bytes) travels
//! in the Add Tx LAN Queues command.
//!
//! [`put`] and [`get`] are the whole codec; the field tables below are
//! Linux's, row for row. Kani proves `get` inverts `put`, that `put`
//! leaves every other bit alone and that the tables do not overlap.

/// Bytes of a packed Rx queue context (`ICE_RXQ_CTX_SZ`).
pub const RXQ_CTX_SIZE: usize = 32;
/// Bytes of a packed Tx queue context (`ICE_TXQ_CTX_SZ`).
pub const TXQ_CTX_SIZE: usize = 22;
/// `ICE_RLAN_BASE_S` / `ICE_TLAN_CTX_BASE_S`: ring bases are in 128-byte units.
pub const BASE_SHIFT: u32 = 7;
/// `ICE_RLAN_CTX_DBUF_S`: the data buffer size is in 128-byte units.
pub const DBUF_SHIFT: u32 = 7;
/// `ICE_RLAN_CTX_HBUF_S`: the header buffer size is in 64-byte units.
pub const HBUF_SHIFT: u32 = 6;

/// Store the low `width` bits of `value` at bit `lsb` of `buf`
/// (little-endian bit order), leaving every other bit unchanged.
/// `width` is 1..=64 and the field must fit in `buf`.
#[inline]
pub fn put(buf: &mut [u8], lsb: u32, width: u32, value: u64) {
    debug_assert!((1..=64).contains(&width));
    debug_assert!((lsb + width) as usize <= buf.len() * 8);
    let mut done = 0u32;
    while done < width {
        let bit = lsb + done;
        let byte = (bit / 8) as usize;
        let off = bit % 8;
        let n = (8 - off).min(width - done);
        let mask = (((1u16 << n) - 1) as u8) << off;
        let chunk = (((value >> done) & ((1u64 << n) - 1)) as u8) << off;
        buf[byte] = (buf[byte] & !mask) | chunk;
        done += n;
    }
}

/// Read `width` bits at bit `lsb` of `buf` (the inverse of [`put`]).
#[inline]
#[must_use]
pub fn get(buf: &[u8], lsb: u32, width: u32) -> u64 {
    debug_assert!((1..=64).contains(&width));
    debug_assert!((lsb + width) as usize <= buf.len() * 8);
    let mut v = 0u64;
    let mut done = 0u32;
    while done < width {
        let bit = lsb + done;
        let byte = (bit / 8) as usize;
        let off = bit % 8;
        let n = (8 - off).min(width - done);
        let chunk = (u64::from(buf[byte]) >> off) & ((1u64 << n) - 1);
        v |= chunk << done;
        done += n;
    }
    v
}

/// The largest value a `width`-bit field holds.
#[inline]
#[must_use]
pub const fn field_max(width: u32) -> u64 {
    if width >= 64 {
        u64::MAX
    } else {
        (1u64 << width) - 1
    }
}

/// One row of a context table: `ICE_CTX_STORE(struct, field, width, lsb)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Field {
    /// Linux's field name.
    pub name: &'static str,
    /// Width in bits.
    pub width: u32,
    /// Least significant bit.
    pub lsb: u32,
}

const fn f(name: &'static str, width: u32, lsb: u32) -> Field {
    Field { name, width, lsb }
}

/// `ice_rlan_ctx_fields[]`.
pub const RLAN_FIELDS: [Field; 20] = [
    f("head", 13, 0),
    f("cpuid", 8, 13),
    f("base", 57, 32),
    f("qlen", 13, 89),
    f("dbuf", 7, 102),
    f("hbuf", 5, 109),
    f("dtype", 2, 114),
    f("dsize", 1, 116),
    f("crcstrip", 1, 117),
    f("l2tsel", 1, 119),
    f("hsplit_0", 4, 120),
    f("hsplit_1", 2, 124),
    f("showiv", 1, 127),
    f("rxmax", 14, 174),
    f("tphrdesc_ena", 1, 193),
    f("tphwdesc_ena", 1, 194),
    f("tphdata_ena", 1, 195),
    f("tphhead_ena", 1, 196),
    f("lrxqthresh", 3, 198),
    f("prefena", 1, 201),
];

/// `ice_tlan_ctx_fields[]`.
pub const TLAN_FIELDS: [Field; 27] = [
    f("base", 57, 0),
    f("port_num", 3, 57),
    f("cgd_num", 5, 60),
    f("pf_num", 3, 65),
    f("vmvf_num", 10, 68),
    f("vmvf_type", 2, 78),
    f("src_vsi", 10, 80),
    f("tsyn_ena", 1, 90),
    f("internal_usage_flag", 1, 91),
    f("alt_vlan", 1, 92),
    f("cpuid", 8, 93),
    f("wb_mode", 1, 101),
    f("tphrd_desc", 1, 102),
    f("tphrd", 1, 103),
    f("tphwr_desc", 1, 104),
    f("cmpq_id", 9, 105),
    f("qnum_in_func", 14, 114),
    f("itr_notification_mode", 1, 128),
    f("adjust_prof_id", 6, 129),
    f("qlen", 13, 135),
    f("quanta_prof_idx", 4, 148),
    f("tso_ena", 1, 152),
    f("tso_qnum", 11, 153),
    f("legacy_int", 1, 164),
    f("drop_ena", 1, 165),
    f("cache_prof_idx", 2, 166),
    f("pkt_shaper_prof_idx", 3, 168),
];

/// `struct ice_rlan_ctx`: an Rx queue's context.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxqCtx {
    /// Head (written by hardware; zero on setup).
    pub head: u16,
    /// CPU id for TPH.
    pub cpuid: u8,
    /// Ring base in 128-byte units (`ring->dma >> ICE_RLAN_BASE_S`).
    pub base: u64,
    /// Ring length in descriptors.
    pub qlen: u16,
    /// Data buffer size in 128-byte units.
    pub dbuf: u8,
    /// Header buffer size in 64-byte units.
    pub hbuf: u8,
    /// Split mode (`enum ice_rx_dtype`).
    pub dtype: u8,
    /// Descriptor size: 0 for 16 bytes, 1 for 32.
    pub dsize: u8,
    /// Strip the CRC.
    pub crcstrip: u8,
    /// Which tag lands in `L2TAG1`.
    pub l2tsel: u8,
    /// Header split, first set (`enum ice_rlan_ctx_rx_hsplit_0`).
    pub hsplit_0: u8,
    /// Header split, second set.
    pub hsplit_1: u8,
    /// Show inner VLAN.
    pub showiv: u8,
    /// Largest frame the queue accepts.
    pub rxmax: u16,
    /// TPH on descriptor reads.
    pub tphrdesc_ena: u8,
    /// TPH on descriptor writes.
    pub tphwdesc_ena: u8,
    /// TPH on data.
    pub tphdata_ena: u8,
    /// TPH on headers.
    pub tphhead_ena: u8,
    /// Low Rx queue threshold, in units of 64 descriptors.
    pub lrxqthresh: u8,
    /// Descriptor prefetch ("normally must be set to 1 at init").
    pub prefena: u8,
}

impl RxqCtx {
    fn values(&self) -> [u64; 20] {
        [
            u64::from(self.head),
            u64::from(self.cpuid),
            self.base,
            u64::from(self.qlen),
            u64::from(self.dbuf),
            u64::from(self.hbuf),
            u64::from(self.dtype),
            u64::from(self.dsize),
            u64::from(self.crcstrip),
            u64::from(self.l2tsel),
            u64::from(self.hsplit_0),
            u64::from(self.hsplit_1),
            u64::from(self.showiv),
            u64::from(self.rxmax),
            u64::from(self.tphrdesc_ena),
            u64::from(self.tphwdesc_ena),
            u64::from(self.tphdata_ena),
            u64::from(self.tphhead_ena),
            u64::from(self.lrxqthresh),
            u64::from(self.prefena),
        ]
    }

    /// Does every field fit its width?
    #[must_use]
    pub fn fits(&self) -> bool {
        self.values()
            .iter()
            .zip(RLAN_FIELDS.iter())
            .all(|(v, f)| *v <= field_max(f.width))
    }

    /// `ice_pack_rxq_ctx()`: the 32 bytes for `QRX_CONTEXT(0..8, q)`.
    /// Values wider than their field are truncated, as `pack_fields()`
    /// would refuse to compile; check [`fits`](Self::fits) first.
    #[must_use]
    pub fn pack(&self) -> [u8; RXQ_CTX_SIZE] {
        let mut b = [0u8; RXQ_CTX_SIZE];
        for (v, f) in self.values().iter().zip(RLAN_FIELDS.iter()) {
            put(&mut b, f.lsb, f.width, *v & field_max(f.width));
        }
        b
    }

    /// `ice_unpack_rxq_ctx()`.
    #[must_use]
    pub fn unpack(b: &[u8; RXQ_CTX_SIZE]) -> Self {
        let g = |i: usize| get(b, RLAN_FIELDS[i].lsb, RLAN_FIELDS[i].width);
        Self {
            head: g(0) as u16,
            cpuid: g(1) as u8,
            base: g(2),
            qlen: g(3) as u16,
            dbuf: g(4) as u8,
            hbuf: g(5) as u8,
            dtype: g(6) as u8,
            dsize: g(7) as u8,
            crcstrip: g(8) as u8,
            l2tsel: g(9) as u8,
            hsplit_0: g(10) as u8,
            hsplit_1: g(11) as u8,
            showiv: g(12) as u8,
            rxmax: g(13) as u16,
            tphrdesc_ena: g(14) as u8,
            tphwdesc_ena: g(15) as u8,
            tphdata_ena: g(16) as u8,
            tphhead_ena: g(17) as u8,
            lrxqthresh: g(18) as u8,
            prefena: g(19) as u8,
        }
    }

    /// The eight dwords for `QRX_CONTEXT(0..8, q)`
    /// (`ice_copy_rxq_ctx_to_hw()`).
    #[must_use]
    pub fn dwords(&self) -> [u32; RXQ_CTX_SIZE / 4] {
        let b = self.pack();
        let mut d = [0u32; RXQ_CTX_SIZE / 4];
        for (i, w) in d.iter_mut().enumerate() {
            *w = u32::from_le_bytes([b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]]);
        }
        d
    }

    /// From the eight dwords (`ice_copy_rxq_ctx_from_hw()`; models).
    #[must_use]
    pub fn from_dwords(d: &[u32; RXQ_CTX_SIZE / 4]) -> Self {
        let mut b = [0u8; RXQ_CTX_SIZE];
        for (i, w) in d.iter().enumerate() {
            b[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        Self::unpack(&b)
    }
}

/// `ICE_TLAN_CTX_VMVF_TYPE_PF`.
pub const VMVF_TYPE_PF: u8 = 2;

/// `struct ice_tlan_ctx`: a Tx queue's context.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxqCtx {
    /// Ring base in 128-byte units.
    pub base: u64,
    /// Logical port.
    pub port_num: u8,
    /// Congestion domain (the TC).
    pub cgd_num: u8,
    /// PF number.
    pub pf_num: u8,
    /// VF/VM number.
    pub vmvf_num: u16,
    /// VF, VMQ or PF (`ICE_TLAN_CTX_VMVF_TYPE_*`).
    pub vmvf_type: u8,
    /// Source VSI (hardware number).
    pub src_vsi: u16,
    /// Tx timestamps allowed.
    pub tsyn_ena: u8,
    /// Internal use.
    pub internal_usage_flag: u8,
    /// Alternate VLAN.
    pub alt_vlan: u8,
    /// CPU id for TPH.
    pub cpuid: u8,
    /// Write-back mode: 0 descriptor write-back.
    pub wb_mode: u8,
    /// TPH on descriptor reads.
    pub tphrd_desc: u8,
    /// TPH on data reads.
    pub tphrd: u8,
    /// TPH on descriptor write-back.
    pub tphwr_desc: u8,
    /// Completion queue id.
    pub cmpq_id: u16,
    /// Queue number within the function.
    pub qnum_in_func: u16,
    /// ITR notification mode.
    pub itr_notification_mode: u8,
    /// Adjustment profile.
    pub adjust_prof_id: u8,
    /// Ring length in descriptors.
    pub qlen: u16,
    /// Quanta profile.
    pub quanta_prof_idx: u8,
    /// TSO enable (`ICE_TX_LEGACY` = 1 in Linux).
    pub tso_ena: u8,
    /// TSO queue number (the absolute queue).
    pub tso_qnum: u16,
    /// Legacy host interface (1) or advanced (0).
    pub legacy_int: u8,
    /// Drop on error.
    pub drop_ena: u8,
    /// Cache profile.
    pub cache_prof_idx: u8,
    /// Packet shaper profile.
    pub pkt_shaper_prof_idx: u8,
}

impl TxqCtx {
    fn values(&self) -> [u64; 27] {
        [
            self.base,
            u64::from(self.port_num),
            u64::from(self.cgd_num),
            u64::from(self.pf_num),
            u64::from(self.vmvf_num),
            u64::from(self.vmvf_type),
            u64::from(self.src_vsi),
            u64::from(self.tsyn_ena),
            u64::from(self.internal_usage_flag),
            u64::from(self.alt_vlan),
            u64::from(self.cpuid),
            u64::from(self.wb_mode),
            u64::from(self.tphrd_desc),
            u64::from(self.tphrd),
            u64::from(self.tphwr_desc),
            u64::from(self.cmpq_id),
            u64::from(self.qnum_in_func),
            u64::from(self.itr_notification_mode),
            u64::from(self.adjust_prof_id),
            u64::from(self.qlen),
            u64::from(self.quanta_prof_idx),
            u64::from(self.tso_ena),
            u64::from(self.tso_qnum),
            u64::from(self.legacy_int),
            u64::from(self.drop_ena),
            u64::from(self.cache_prof_idx),
            u64::from(self.pkt_shaper_prof_idx),
        ]
    }

    /// Does every field fit its width?
    #[must_use]
    pub fn fits(&self) -> bool {
        self.values()
            .iter()
            .zip(TLAN_FIELDS.iter())
            .all(|(v, f)| *v <= field_max(f.width))
    }

    /// `ice_pack_txq_ctx()`.
    #[must_use]
    pub fn pack(&self) -> [u8; TXQ_CTX_SIZE] {
        let mut b = [0u8; TXQ_CTX_SIZE];
        for (v, f) in self.values().iter().zip(TLAN_FIELDS.iter()) {
            put(&mut b, f.lsb, f.width, *v & field_max(f.width));
        }
        b
    }

    /// The inverse of [`pack`](Self::pack) (models).
    #[must_use]
    pub fn unpack(b: &[u8; TXQ_CTX_SIZE]) -> Self {
        let g = |i: usize| get(b, TLAN_FIELDS[i].lsb, TLAN_FIELDS[i].width);
        Self {
            base: g(0),
            port_num: g(1) as u8,
            cgd_num: g(2) as u8,
            pf_num: g(3) as u8,
            vmvf_num: g(4) as u16,
            vmvf_type: g(5) as u8,
            src_vsi: g(6) as u16,
            tsyn_ena: g(7) as u8,
            internal_usage_flag: g(8) as u8,
            alt_vlan: g(9) as u8,
            cpuid: g(10) as u8,
            wb_mode: g(11) as u8,
            tphrd_desc: g(12) as u8,
            tphrd: g(13) as u8,
            tphwr_desc: g(14) as u8,
            cmpq_id: g(15) as u16,
            qnum_in_func: g(16) as u16,
            itr_notification_mode: g(17) as u8,
            adjust_prof_id: g(18) as u8,
            qlen: g(19) as u16,
            quanta_prof_idx: g(20) as u8,
            tso_ena: g(21) as u8,
            tso_qnum: g(22) as u16,
            legacy_int: g(23) as u8,
            drop_ena: g(24) as u8,
            cache_prof_idx: g(25) as u8,
            pkt_shaper_prof_idx: g(26) as u8,
        }
    }
}

/// Do the rows of `table` occupy disjoint bit ranges within `bytes`?
#[must_use]
pub fn table_is_disjoint(table: &[Field], bytes: usize) -> bool {
    for (i, a) in table.iter().enumerate() {
        if a.width == 0 || a.width > 64 || (a.lsb + a.width) as usize > bytes * 8 {
            return false;
        }
        for b in &table[i + 1..] {
            if a.lsb < b.lsb + b.width && b.lsb < a.lsb + a.width {
                return false;
            }
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn tables_are_disjoint_and_fit() {
        assert!(table_is_disjoint(&RLAN_FIELDS, RXQ_CTX_SIZE));
        assert!(table_is_disjoint(&TLAN_FIELDS, TXQ_CTX_SIZE));
    }

    #[test]
    fn linux_rx_setup_packs_where_the_datasheet_says() {
        // ice_setup_rx_ctx() for a 512-entry ring at 0x1_0000_0000, 2 KiB buffers.
        let c = RxqCtx {
            base: 0x1_0000_0000 >> BASE_SHIFT,
            qlen: 512,
            dbuf: (2048 >> DBUF_SHIFT) as u8,
            dsize: 1,
            crcstrip: 1,
            l2tsel: 1,
            rxmax: 1522,
            lrxqthresh: 1,
            prefena: 1,
            ..RxqCtx::default()
        };
        let d = c.dwords();
        // base at bit 32: dword 1 holds bits 32..64.
        assert_eq!(d[1], (0x1_0000_0000u64 >> 7) as u32);
        // qlen at 89: dword 2 bits 25..32 hold its low 7 bits, dword 3 the rest.
        assert_eq!(d[2] >> 25, 512 & 0x7F);
        assert_eq!(RxqCtx::from_dwords(&d), c);
    }

    /// A field-by-field model: each bit set by `put` is at `lsb + i`.
    fn bits(buf: &[u8]) -> Vec<bool> {
        (0..buf.len() * 8)
            .map(|n| buf[n / 8] >> (n % 8) & 1 == 1)
            .collect()
    }

    proptest! {
        #[test]
        fn put_then_get(init in proptest::collection::vec(any::<u8>(), 32), lsb in 0u32..192, width in 1u32..=64, v: u64) {
            prop_assume!(lsb + width <= 256);
            let mut b = init.clone();
            put(&mut b, lsb, width, v);
            prop_assert_eq!(get(&b, lsb, width), v & field_max(width));
            let (before, after) = (bits(&init), bits(&b));
            for n in 0..256u32 {
                if n < lsb || n >= lsb + width {
                    prop_assert_eq!(before[n as usize], after[n as usize]);
                } else {
                    prop_assert_eq!(after[n as usize], (v >> (n - lsb)) & 1 == 1);
                }
            }
        }

        #[test]
        fn rxq_ctx_roundtrips(head in 0u16..8192, cpuid: u8, base in 0u64..(1 << 57), qlen in 0u16..8192,
                              dbuf in 0u8..128, hbuf in 0u8..32, dtype in 0u8..4, rxmax in 0u16..16384,
                              bits1 in 0u8..2, thresh in 0u8..8) {
            let c = RxqCtx { head, cpuid, base, qlen, dbuf, hbuf, dtype, dsize: bits1, crcstrip: 1 - bits1,
                l2tsel: bits1, hsplit_0: dtype, hsplit_1: dtype & 3, showiv: bits1, rxmax,
                tphrdesc_ena: bits1, tphwdesc_ena: 0, tphdata_ena: 1, tphhead_ena: bits1, lrxqthresh: thresh, prefena: 1 };
            prop_assert!(c.fits());
            prop_assert_eq!(RxqCtx::unpack(&c.pack()), c);
            prop_assert_eq!(RxqCtx::from_dwords(&c.dwords()), c);
        }

        #[test]
        fn txq_ctx_roundtrips(base in 0u64..(1 << 57), port in 0u8..8, pf in 0u8..8, vsi in 0u16..1024,
                              qlen in 0u16..8192, qnum in 0u16..2048, cgd in 0u8..32) {
            let c = TxqCtx { base, port_num: port, cgd_num: cgd, pf_num: pf, src_vsi: vsi, qlen, tso_ena: 1,
                tso_qnum: qnum, legacy_int: 1, tsyn_ena: 1, vmvf_type: VMVF_TYPE_PF, qnum_in_func: qnum,
                ..TxqCtx::default() };
            prop_assert!(c.fits());
            prop_assert_eq!(TxqCtx::unpack(&c.pack()), c);
        }
    }
}
