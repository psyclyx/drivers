//! LAN Tx queue commands (Linux `ice_adminq_cmd.h` `struct ice_aqc_add_txqs`,
//! `struct ice_aqc_add_tx_qgrp`, `struct ice_aqc_add_txqs_perq`,
//! `struct ice_aqc_dis_txqs`, `struct ice_aqc_dis_txq_item`; `ice_common.c`
//! `ice_aq_add_lan_txq()`, `ice_ena_vsi_txq()`, `ice_aq_dis_lan_txq()`;
//! `ice_base.c` `ice_setup_tx_ctx()`, `ice_vsi_cfg_txq()`).
//!
//! Firmware creates a Tx queue: the driver sends its packed context and
//! the scheduler node to hang it under, and gets back the queue's TEID.

use hw::ByteSource;

use crate::wire::aq::opc;
use crate::wire::ctx::{TXQ_CTX_SIZE, TxqCtx};
use crate::wire::sched::{ELEM_SIZE, Elem, elem_type};
use libie::Desc;

/// Bytes of one group header.
pub const GRP_HDR: usize = 8;
/// Bytes of one queue entry (`struct ice_aqc_add_txqs_perq`).
pub const PERQ: usize = 2 + 2 + 4 + TXQ_CTX_SIZE + 2 + ELEM_SIZE;
/// Bytes of an Add Tx LAN Queues buffer for one queue in one group.
pub const ADD_ONE: usize = GRP_HDR + PERQ;
/// Offset of the returned `q_teid` in that buffer.
pub const Q_TEID_OFFSET: usize = GRP_HDR + 4;
/// `ICE_AQC_Q_DIS_CMD_FLUSH_PIPE`.
pub const DIS_FLUSH_PIPE: u8 = 1 << 3;
/// `ICE_AQC_Q_DIS_TIMEOUT_S`.
pub const DIS_TIMEOUT_S: u16 = 10;
/// Bytes of a Disable Tx LAN Queues buffer for one queue (odd `num_qs`:
/// no padding).
pub const DIS_ONE: usize = 8;

/// The Add Tx LAN Queues (`0x0C30`) command for one group.
#[must_use]
pub const fn add_txqs() -> Desc {
    Desc::direct(opc::ADD_TXQS).with_p8(0, 1).reads_buffer()
}

/// The buffer adding absolute Tx queue `txq_id` with context `ctx` under
/// scheduler node `parent` (`ice_vsi_cfg_txq()` + `ice_ena_vsi_txq()`).
#[must_use]
pub fn add_txq(parent: u32, txq_id: u16, ctx: &TxqCtx) -> [u8; ADD_ONE] {
    let mut b = [0u8; ADD_ONE];
    b[0..4].copy_from_slice(&parent.to_le_bytes());
    b[4] = 1;
    let q = GRP_HDR;
    b[q..q + 2].copy_from_slice(&txq_id.to_le_bytes());
    b[q + 8..q + 8 + TXQ_CTX_SIZE].copy_from_slice(&ctx.pack());
    let info = q + 8 + TXQ_CTX_SIZE + 2;
    b[info..info + ELEM_SIZE].copy_from_slice(&Elem::default_bw(elem_type::UNDEFINED).encode());
    b
}

/// One queue of an Add Tx LAN Queues buffer, decoded (models).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AddedTxq {
    /// The group's parent node.
    pub parent: u32,
    /// Absolute queue.
    pub txq_id: u16,
    /// Its context.
    pub ctx: TxqCtx,
}

impl AddedTxq {
    /// Decode the first queue of the first group.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(s: &S) -> Self {
        Self {
            parent: s.u32_at(0),
            txq_id: s.u16_at(GRP_HDR),
            ctx: TxqCtx::unpack(&s.array_at(GRP_HDR + 8)),
        }
    }
}

/// The Disable Tx LAN Queues (`0x0C31`) command for one group, no reset
/// (`ice_aq_dis_lan_txq()` with `ICE_NO_RESET`: flush, timeout 5).
#[must_use]
pub const fn dis_txqs() -> Desc {
    Desc::direct(opc::DIS_TXQS)
        .with_p8(0, DIS_FLUSH_PIPE)
        .with_p8(1, 1)
        .with_p16(2, 5 << DIS_TIMEOUT_S)
        .reads_buffer()
}

/// The buffer disabling `txq_id` under its parent node.
#[must_use]
pub fn dis_txq(parent: u32, txq_id: u16) -> [u8; DIS_ONE] {
    let mut b = [0u8; DIS_ONE];
    b[0..4].copy_from_slice(&parent.to_le_bytes());
    b[4] = 1;
    b[6..8].copy_from_slice(&txq_id.to_le_bytes());
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn add_buffer_layout() {
        assert_eq!(PERQ, 48);
        let ctx = TxqCtx {
            base: 0x1234,
            qlen: 256,
            ..TxqCtx::default()
        };
        let b = add_txq(77, 9, &ctx);
        let a = AddedTxq::read(&b[..]);
        assert_eq!((a.parent, a.txq_id, a.ctx), (77, 9, ctx));
        assert_eq!(b[GRP_HDR + 8 + TXQ_CTX_SIZE + 2 + 1], 0b111);
        let d = dis_txq(5, 3);
        assert_eq!(d, [5, 0, 0, 0, 1, 0, 3, 0]);
    }
}
