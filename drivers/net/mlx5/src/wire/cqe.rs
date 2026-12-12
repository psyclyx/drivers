//! 64-byte completion queue entries (`struct mlx5_cqe64`,
//! `struct mlx5_err_cqe` in `device.h`; opcodes in `cq.h`).

/// Bytes of a CQE (`cqe_sz = 64`).
pub const CQE_SIZE: usize = 64;
/// `log2` of [`CQE_SIZE`].
pub const CQE_SHIFT: u32 = 6;
/// Offset of `op_own`: opcode in the high nibble, ownership in bit 0.
pub const OP_OWN: usize = 0x3f;
/// What the host writes to every `op_own` before the CQ is created
/// (`mlx5e_alloc_cq_common()`: an invalid opcode, owner 1).
pub const OP_OWN_INIT: u8 = 0xf1;
/// `MLX5_CQE_OWNER_MASK`.
pub const OWNER_MASK: u8 = 0x1;

/// Offsets of the fields read.
mod off {
    pub(super) const RSS_HASH_RESULT: usize = 12;
    pub(super) const RSS_HASH_TYPE: usize = 16;
    pub(super) const HDS_IP_EXT: usize = 28;
    pub(super) const L4_L3_HDR_TYPE: usize = 29;
    pub(super) const VLAN_INFO: usize = 30;
    pub(super) const BYTE_CNT: usize = 44;
    pub(super) const VENDOR_ERR_SYND: usize = 54;
    pub(super) const SYNDROME: usize = 55;
    pub(super) const SOP_DROP_QPN: usize = 56;
    pub(super) const WQE_COUNTER: usize = 60;
}

/// CQE opcodes (`MLX5_CQE_*`).
pub mod opcode {
    /// A send completed.
    pub const REQ: u8 = 0;
    /// RDMA write with immediate received.
    pub const RESP_WR_IMM: u8 = 1;
    /// A packet was received.
    pub const RESP_SEND: u8 = 2;
    /// A packet with immediate data was received.
    pub const RESP_SEND_IMM: u8 = 3;
    /// A packet with invalidate was received.
    pub const RESP_SEND_INV: u8 = 4;
    /// A resize completed.
    pub const RESIZE_CQ: u8 = 5;
    /// A send failed.
    pub const REQ_ERR: u8 = 13;
    /// A receive failed.
    pub const RESP_ERR: u8 = 14;
    /// Not a valid entry.
    pub const INVALID: u8 = 15;
}

/// Error syndromes (`MLX5_CQE_SYNDROME_*`).
pub mod syndrome {
    /// Local length error.
    pub const LOCAL_LENGTH_ERR: u8 = 0x01;
    /// Local QP operation error.
    pub const LOCAL_QP_OP_ERR: u8 = 0x02;
    /// Local protection error.
    pub const LOCAL_PROT_ERR: u8 = 0x04;
    /// Work request flushed (`MLX5_CQE_SYNDROME_WR_FLUSH_ERR`).
    pub const WR_FLUSH_ERR: u8 = 0x05;
    /// Memory window bind error.
    pub const MW_BIND_ERR: u8 = 0x06;
    /// Bad response error.
    pub const BAD_RESP_ERR: u8 = 0x10;
    /// Local access error.
    pub const LOCAL_ACCESS_ERR: u8 = 0x11;
}

/// `hds_ip_ext` checksum bits (`CQE_L2_OK`, `CQE_L3_OK`, `CQE_L4_OK`).
pub mod checks {
    /// The L2 header checked out.
    pub const L2_OK: u8 = 1 << 0;
    /// The L3 checksum checked out.
    pub const L3_OK: u8 = 1 << 1;
    /// The L4 checksum checked out.
    pub const L4_OK: u8 = 1 << 2;
}

/// A CQE, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Cqe {
    /// `MLX5_CQE_*` ([`opcode`]).
    pub opcode: u8,
    /// `wqe_counter`: the producer counter of the WQE this completes.
    pub wqe_counter: u16,
    /// `byte_cnt`: bytes received.
    pub byte_cnt: u32,
    /// `rss_hash_result`.
    pub rss_hash: u32,
    /// `rss_hash_type`.
    pub rss_hash_type: u8,
    /// `hds_ip_ext` ([`checks`]).
    pub checks: u8,
    /// `l4_l3_hdr_type`: bit 0 says a VLAN tag was stripped.
    pub l4_l3_hdr_type: u8,
    /// `vlan_info`.
    pub vlan_info: u16,
    /// Error CQEs: `syndrome`.
    pub syndrome: u8,
    /// Error CQEs: `vendor_err_synd`.
    pub vendor_syndrome: u8,
    /// `sop_drop_qpn` / `s_wqe_opcode_qpn`, low 24 bits.
    pub qpn: u32,
}

#[inline(always)]
fn be32(b: &[u8; CQE_SIZE], at: usize) -> u32 {
    u32::from_be_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

impl Cqe {
    /// Decode an entry the software owns.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; CQE_SIZE]) -> Self {
        Self {
            opcode: b[OP_OWN] >> 4,
            wqe_counter: u16::from_be_bytes([b[off::WQE_COUNTER], b[off::WQE_COUNTER + 1]]),
            byte_cnt: be32(b, off::BYTE_CNT),
            rss_hash: be32(b, off::RSS_HASH_RESULT),
            rss_hash_type: b[off::RSS_HASH_TYPE],
            checks: b[off::HDS_IP_EXT],
            l4_l3_hdr_type: b[off::L4_L3_HDR_TYPE],
            vlan_info: u16::from_be_bytes([b[off::VLAN_INFO], b[off::VLAN_INFO + 1]]),
            syndrome: b[off::SYNDROME],
            vendor_syndrome: b[off::VENDOR_ERR_SYND],
            qpn: be32(b, off::SOP_DROP_QPN) & 0xff_ffff,
        }
    }

    /// The bytes of this entry with ownership bit `owner` (what a device
    /// writes; for models and tests).
    #[must_use]
    pub fn encode(&self, owner: u8) -> [u8; CQE_SIZE] {
        let mut b = [0u8; CQE_SIZE];
        b[off::RSS_HASH_RESULT..off::RSS_HASH_RESULT + 4]
            .copy_from_slice(&self.rss_hash.to_be_bytes());
        b[off::RSS_HASH_TYPE] = self.rss_hash_type;
        b[off::HDS_IP_EXT] = self.checks;
        b[off::L4_L3_HDR_TYPE] = self.l4_l3_hdr_type;
        b[off::VLAN_INFO..off::VLAN_INFO + 2].copy_from_slice(&self.vlan_info.to_be_bytes());
        b[off::BYTE_CNT..off::BYTE_CNT + 4].copy_from_slice(&self.byte_cnt.to_be_bytes());
        b[off::VENDOR_ERR_SYND] = self.vendor_syndrome;
        b[off::SYNDROME] = self.syndrome;
        b[off::SOP_DROP_QPN..off::SOP_DROP_QPN + 4]
            .copy_from_slice(&(self.qpn & 0xff_ffff).to_be_bytes());
        b[off::WQE_COUNTER..off::WQE_COUNTER + 2].copy_from_slice(&self.wqe_counter.to_be_bytes());
        b[OP_OWN] = (self.opcode << 4) | (owner & OWNER_MASK);
        b
    }

    /// Is this an error completion?
    #[inline]
    #[must_use]
    pub const fn is_error(&self) -> bool {
        self.opcode == opcode::REQ_ERR || self.opcode == opcode::RESP_ERR
    }

    /// Did the device strip a VLAN tag (`cqe_has_vlan()`)?
    #[inline]
    #[must_use]
    pub const fn has_vlan(&self) -> bool {
        self.l4_l3_hdr_type & 1 != 0
    }
}

/// Is the CQE with ownership bit `owner` at consumer counter `cc` of a CQ
/// of `1 << log_size` entries the software's (`mlx5_cqwq_get_cqe()`:
/// `owner == wrap_cnt & 1`)?
#[inline(always)]
#[must_use]
pub const fn cqe_is_sw(op_own: u8, cc: u32, log_size: u32) -> bool {
    (op_own & OWNER_MASK) as u32 == (cc >> log_size) & 1
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn the_initial_value_is_not_valid_on_the_first_pass() {
        assert!(!cqe_is_sw(OP_OWN_INIT, 0, 6));
        assert!(cqe_is_sw(OP_OWN_INIT, 64, 6));
        assert_eq!(OP_OWN_INIT >> 4, opcode::INVALID);
    }

    proptest! {
        #[test]
        fn cqes_round_trip(op in 0u8..16, ctr: u16, n: u32, h: u32, c in 0u8..8, v: u16, s: u8, q in 0u32..0x100_0000) {
            let e = Cqe { opcode: op, wqe_counter: ctr, byte_cnt: n, rss_hash: h, rss_hash_type: s, checks: c,
                          l4_l3_hdr_type: c, vlan_info: v, syndrome: s, vendor_syndrome: s ^ 1, qpn: q };
            let b = e.encode(1);
            prop_assert_eq!(b[OP_OWN] & 1, 1);
            prop_assert_eq!(Cqe::decode(&b), e);
        }
    }
}
