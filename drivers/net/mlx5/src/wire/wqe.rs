//! Work queue entry segments (`struct mlx5_wqe_ctrl_seg`,
//! `struct mlx5_wqe_eth_seg`, `struct mlx5_wqe_data_seg` in `qp.h`) and
//! the send-WQE size arithmetic (`MLX5_SEND_WQE_BB`, `MLX5_SEND_WQE_DS`).
//!
//! A send WQE is a control segment, an Ethernet segment and one data
//! segment per buffer, 16 bytes each, in 64-byte basic blocks (WQEBBs).
//! A receive WQE on a cyclic RQ is one data segment.

/// Bytes of a send basic block (`MLX5_SEND_WQE_BB`).
pub const SEND_WQE_BB: usize = 64;
/// `log2` of [`SEND_WQE_BB`].
pub const SEND_WQE_SHIFT: u32 = 6;
/// Bytes of a data segment unit (`MLX5_SEND_WQE_DS`).
pub const SEND_WQE_DS: usize = 16;
/// The largest send WQE in basic blocks (`MLX5_SEND_WQE_MAX_WQEBBS`).
pub const MAX_WQEBBS: u32 = 16;
/// Segments before the data segments of an Ethernet send (control +
/// Ethernet).
pub const HEADER_DS: u32 = 2;
/// The most data segments one send WQE carries here.
pub const MAX_DATA_SEGS: u32 = MAX_WQEBBS * 4 - HEADER_DS;
/// Bytes of a cyclic RQ entry with one data segment
/// (`struct mlx5e_rx_wqe_cyc`): `log_wq_stride = 4`.
pub const RECV_WQE_SIZE: usize = 16;
/// `log2` of [`RECV_WQE_SIZE`].
pub const RECV_WQE_SHIFT: u32 = 4;

/// `MLX5_OPCODE_NOP`.
pub const OPCODE_NOP: u8 = 0x00;
/// `MLX5_OPCODE_SEND`.
pub const OPCODE_SEND: u8 = 0x0a;
/// `MLX5_OPCODE_LSO`: a send the device segments at `mss`.
pub const OPCODE_LSO: u8 = 0x0e;
/// Header bytes inside the Ethernet segment itself
/// (`INL_HDR_START_SZ`, `inline_hdr.start`).
pub const INL_HDR_START_SZ: u32 = 2;
/// The most header bytes an LSO send inlines here: Linux's bound
/// (`MLX5E_MAX_TX_INLINE_DS` covers 366 bytes) rounded down to what
/// leaves room for a data segment in a 16-block WQE.
pub const MAX_INLINE_HEADER: u32 = 256;
/// `fm_ce_se`: request a CQE for this WQE (`MLX5_WQE_CTRL_CQ_UPDATE`).
pub const CTRL_CQ_UPDATE: u8 = 2 << 2;
/// Offset of `fm_ce_se` in the control segment.
pub const CTRL_FM_CE_SE: usize = 11;
/// `cs_flags`: compute the IPv4 header checksum (`MLX5_ETH_WQE_L3_CSUM`).
pub const ETH_WQE_L3_CSUM: u8 = 1 << 6;
/// `cs_flags`: compute the TCP/UDP checksum (`MLX5_ETH_WQE_L4_CSUM`).
pub const ETH_WQE_L4_CSUM: u8 = 1 << 7;
/// `MLX5_WQE_CTRL_DS_MASK`.
pub const CTRL_DS_MASK: u32 = 0x3f;

/// Data segments → basic blocks: `DIV_ROUND_UP(ds_cnt, MLX5_SEND_WQEBB_NUM_DS)`.
#[inline(always)]
#[must_use]
pub const fn wqebbs_for(ds: u32) -> u32 {
    ds.div_ceil((SEND_WQE_BB / SEND_WQE_DS) as u32)
}

/// The layout of an LSO send with an inlined header of `ihs` bytes and
/// `segs` data segments (`mlx5e_sq_calc_wqe_attr()`): the 16-byte units
/// the header takes past the Ethernet segment (`ds_cnt_inl`) and the
/// WQE's units in all (`ds_cnt`). `None` when the header is shorter than
/// [`INL_HDR_START_SZ`] or longer than [`MAX_INLINE_HEADER`], or the WQE
/// would exceed [`MAX_WQEBBS`].
#[inline]
#[must_use]
pub const fn lso_ds(ihs: u32, segs: u32) -> Option<(u32, u32)> {
    if ihs < INL_HDR_START_SZ || ihs > MAX_INLINE_HEADER || segs == 0 {
        return None;
    }
    let inl = (ihs - INL_HDR_START_SZ).div_ceil(SEND_WQE_DS as u32);
    let ds = HEADER_DS + inl + segs;
    if ds > MAX_WQEBBS * 4 {
        return None;
    }
    Some((inl, ds))
}

/// The control segment.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CtrlSeg {
    /// `MLX5_OPCODE_*`.
    pub opcode: u8,
    /// The WQE's producer counter (`opmod_idx_opcode` bits 23..8).
    pub wqe_index: u16,
    /// `qpn_ds` bits 31..8: the SQ.
    pub sqn: u32,
    /// `qpn_ds` bits 5..0: 16-byte units in the WQE.
    pub ds: u8,
    /// `fm_ce_se`.
    pub fm_ce_se: u8,
}

impl CtrlSeg {
    /// The 16 bytes.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; 16] {
        let mut b = [0u8; 16];
        let dw0 = (u32::from(self.wqe_index) << 8) | u32::from(self.opcode);
        let dw1 = (self.sqn << 8) | (u32::from(self.ds) & CTRL_DS_MASK);
        b[0..4].copy_from_slice(&dw0.to_be_bytes());
        b[4..8].copy_from_slice(&dw1.to_be_bytes());
        b[CTRL_FM_CE_SE] = self.fm_ce_se;
        b
    }
    /// From 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; 16]) -> Self {
        let dw0 = u32::from_be_bytes([b[0], b[1], b[2], b[3]]);
        let dw1 = u32::from_be_bytes([b[4], b[5], b[6], b[7]]);
        Self {
            opcode: dw0 as u8,
            wqe_index: (dw0 >> 8) as u16,
            sqn: dw1 >> 8,
            ds: (dw1 & CTRL_DS_MASK) as u8,
            fm_ce_se: b[CTRL_FM_CE_SE],
        }
    }
}

/// The Ethernet segment: checksum flags, the LSO segment size and the
/// inlined header's size and first two bytes (the rest of an inlined
/// header follows in the next 16-byte units).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EthSeg {
    /// `cs_flags`.
    pub cs_flags: u8,
    /// `mss`.
    pub mss: u16,
    /// `inline_hdr.sz`.
    pub inline_sz: u16,
    /// `inline_hdr.start`.
    pub inline_start: [u8; 2],
}

impl EthSeg {
    /// The 16 bytes.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; 16] {
        let mut b = [0u8; 16];
        b[4] = self.cs_flags;
        b[6..8].copy_from_slice(&self.mss.to_be_bytes());
        b[12..14].copy_from_slice(&self.inline_sz.to_be_bytes());
        b[14..16].copy_from_slice(&self.inline_start);
        b
    }
    /// From 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; 16]) -> Self {
        Self {
            cs_flags: b[4],
            mss: u16::from_be_bytes([b[6], b[7]]),
            inline_sz: u16::from_be_bytes([b[12], b[13]]),
            inline_start: [b[14], b[15]],
        }
    }
}

/// A data segment: one buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DataSeg {
    /// `byte_count`.
    pub byte_count: u32,
    /// `lkey`: the memory key the address is translated through.
    pub lkey: u32,
    /// `addr`.
    pub addr: u64,
}

impl DataSeg {
    /// The 16 bytes.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; 16] {
        let mut b = [0u8; 16];
        b[0..4].copy_from_slice(&self.byte_count.to_be_bytes());
        b[4..8].copy_from_slice(&self.lkey.to_be_bytes());
        b[8..16].copy_from_slice(&self.addr.to_be_bytes());
        b
    }
    /// From 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; 16]) -> Self {
        Self {
            byte_count: u32::from_be_bytes([b[0], b[1], b[2], b[3]]),
            lkey: u32::from_be_bytes([b[4], b[5], b[6], b[7]]),
            addr: u64::from_be_bytes([b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]]),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn a_one_buffer_send_is_three_segments_in_one_block() {
        assert_eq!(wqebbs_for(HEADER_DS + 1), 1);
        assert_eq!(wqebbs_for(HEADER_DS + 2), 1);
        assert_eq!(wqebbs_for(HEADER_DS + 3), 2);
        assert_eq!(wqebbs_for(HEADER_DS + MAX_DATA_SEGS), MAX_WQEBBS);
    }

    #[test]
    fn lso_layout_follows_mlx5e_sq_calc_wqe_attr() {
        // TCP/IPv4: 54 header bytes, 52 past inline_hdr.start: 4 units
        assert_eq!(lso_ds(54, 1), Some((4, 7)));
        assert_eq!(lso_ds(2, 1), Some((0, 3)));
        assert_eq!(lso_ds(1, 1), None);
        assert_eq!(lso_ds(MAX_INLINE_HEADER + 1, 1), None);
        assert_eq!(lso_ds(54, 0), None);
        // 2 + 4 + 58 = 64 units fit; one more does not
        assert_eq!(lso_ds(54, 58), Some((4, 64)));
        assert_eq!(lso_ds(54, 59), None);
        let e = EthSeg {
            cs_flags: ETH_WQE_L3_CSUM | ETH_WQE_L4_CSUM,
            mss: 1448,
            inline_sz: 54,
            inline_start: [0xaa, 0xbb],
        };
        let b = e.encode();
        assert_eq!(&b[4..8], &[0xc0, 0, 0x05, 0xa8]);
        assert_eq!(&b[12..16], &[0, 54, 0xaa, 0xbb]);
    }

    #[test]
    fn ctrl_segment_matches_txwqe_complete() {
        // cseg->opmod_idx_opcode = cpu_to_be32((sq->pc << 8) | attr->opcode)
        let c = CtrlSeg {
            opcode: OPCODE_SEND,
            wqe_index: 0x1234,
            sqn: 0x56,
            ds: 3,
            fm_ce_se: CTRL_CQ_UPDATE,
        };
        let b = c.encode();
        assert_eq!(&b[..8], &[0x00, 0x12, 0x34, 0x0a, 0x00, 0x00, 0x56, 0x03]);
        assert_eq!(b[11], 8);
    }

    proptest! {
        #[test]
        fn segments_round_trip(op: u8, idx: u16, sqn in 0u32..0x100_0000, ds in 0u8..64, f: u8,
                               cs: u8, mss: u16, n: u32, k: u32, a: u64) {
            let c = CtrlSeg { opcode: op, wqe_index: idx, sqn, ds, fm_ce_se: f };
            prop_assert_eq!(CtrlSeg::decode(&c.encode()), c);
            let e = EthSeg { cs_flags: cs, mss, inline_sz: idx, inline_start: [op, f] };
            prop_assert_eq!(EthSeg::decode(&e.encode()), e);
            let d = DataSeg { byte_count: n, lkey: k, addr: a };
            prop_assert_eq!(DataSeg::decode(&d.encode()), d);
        }
    }
}
