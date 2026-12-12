//! TX queue allocation commands (`fw/api/txq.h` `struct
//! iwl_tx_queue_cfg_cmd`/`_rsp`, `fw/api/datapath.h` `struct
//! iwl_scd_queue_cfg_cmd`; sent by `iwl_txq_dyn_alloc()`).
//!
//! On the gen2 transport the firmware owns TX queue numbering: the host
//! allocates the TFD ring and byte-count table, sends their addresses, and
//! the response names the queue and the write pointer to start from.
//!
//! Before 22000 the host owns the hardware queues: it points the FH at a
//! queue's TFD ring and tells the firmware's scheduler about it with
//! `SCD_QUEUE_CFG` (`struct iwl_scd_txq_cfg_cmd`, `iwl_mvm_enable_txq()`).

use crate::wire::cmd::{CmdId, group, op};
use crate::wire::tfd::tfd_queue_cb_size;

/// `TX_QUEUE_CFG_ENABLE_QUEUE`.
pub const TX_QUEUE_CFG_ENABLE_QUEUE: u16 = 1 << 0;
/// `TX_QUEUE_CFG_TFD_SHORT_FORMAT`.
pub const TX_QUEUE_CFG_TFD_SHORT_FORMAT: u16 = 1 << 1;
/// `IWL_SCD_QUEUE_ADD`.
pub const IWL_SCD_QUEUE_ADD: u32 = 0;
/// `IWL_SCD_QUEUE_REMOVE`.
pub const IWL_SCD_QUEUE_REMOVE: u32 = 1;
/// `sizeof(struct iwl_tx_queue_cfg_cmd)`.
pub const TX_QUEUE_CFG_CMD_SIZE: usize = 24;
/// `sizeof(struct iwl_scd_queue_cfg_cmd)`.
pub const SCD_QUEUE_CFG_CMD_SIZE: usize = 36;
/// `sizeof(struct iwl_tx_queue_cfg_rsp)`.
pub const TX_QUEUE_CFG_RSP_SIZE: usize = 8;

/// A queue to allocate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueAdd {
    /// The stations the queue serves (one bit for version 0).
    pub sta_mask: u32,
    /// The TID.
    pub tid: u8,
    /// `TX_QUEUE_CFG_*` flags (version 0 adds `ENABLE_QUEUE` itself).
    pub flags: u16,
    /// TFD ring entries (a power of two).
    pub size: u32,
    /// The byte-count table's address.
    pub byte_cnt_addr: u64,
    /// The TFD ring's address.
    pub tfdq_addr: u64,
}

/// The command `iwl_txq_dyn_alloc()` sends for firmware with
/// `queue_alloc_cmd_ver` (0, 3 or 4): its id and payload. `None` for a
/// version Linux refuses (`-EOPNOTSUPP`) or a version-0 station mask that
/// is not exactly one station (`-EINVAL`).
#[must_use]
pub fn encode_add(
    q: &QueueAdd,
    cmd_ver: u8,
) -> Option<(CmdId, [u8; SCD_QUEUE_CFG_CMD_SIZE], usize)> {
    let mut b = [0u8; SCD_QUEUE_CFG_CMD_SIZE];
    match cmd_ver {
        0 => {
            if q.sta_mask.count_ones() != 1 {
                return None;
            }
            b[0] = q.sta_mask.trailing_zeros() as u8;
            b[1] = q.tid;
            b[2..4].copy_from_slice(&(q.flags | TX_QUEUE_CFG_ENABLE_QUEUE).to_le_bytes());
            b[4..8].copy_from_slice(&tfd_queue_cb_size(q.size).to_le_bytes());
            b[8..16].copy_from_slice(&q.byte_cnt_addr.to_le_bytes());
            b[16..24].copy_from_slice(&q.tfdq_addr.to_le_bytes());
            Some((CmdId::legacy(op::SCD_QUEUE_CFG), b, TX_QUEUE_CFG_CMD_SIZE))
        }
        3 | 4 => {
            b[0..4].copy_from_slice(&IWL_SCD_QUEUE_ADD.to_le_bytes());
            b[4..8].copy_from_slice(&q.sta_mask.to_le_bytes());
            b[8] = q.tid;
            b[12..16].copy_from_slice(&u32::from(q.flags).to_le_bytes());
            b[16..20].copy_from_slice(&tfd_queue_cb_size(q.size).to_le_bytes());
            b[20..28].copy_from_slice(&q.byte_cnt_addr.to_le_bytes());
            b[28..36].copy_from_slice(&q.tfdq_addr.to_le_bytes());
            Some((
                CmdId::wide(group::DATA_PATH, op::SCD_QUEUE_CONFIG_CMD).with_version(cmd_ver),
                b,
                SCD_QUEUE_CFG_CMD_SIZE,
            ))
        }
        _ => None,
    }
}

/// Decode either form of the allocation command (for models): the
/// addresses, ring size, station mask and TID.
#[must_use]
pub fn decode_add(id: CmdId, b: &[u8]) -> Option<QueueAdd> {
    let le32 = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
    let le64 = |o: usize| u64::from(le32(o)) | (u64::from(le32(o + 4)) << 32);
    if id.group == group::LEGACY
        && id.opcode == op::SCD_QUEUE_CFG
        && b.len() >= TX_QUEUE_CFG_CMD_SIZE
    {
        Some(QueueAdd {
            sta_mask: 1u32.checked_shl(u32::from(b[0])).unwrap_or(0),
            tid: b[1],
            flags: u16::from_le_bytes([b[2], b[3]]),
            size: 1u32.checked_shl(le32(4) + 3).unwrap_or(0),
            byte_cnt_addr: le64(8),
            tfdq_addr: le64(16),
        })
    } else if id.group == group::DATA_PATH
        && id.opcode == op::SCD_QUEUE_CONFIG_CMD
        && b.len() >= SCD_QUEUE_CFG_CMD_SIZE
        && le32(0) == IWL_SCD_QUEUE_ADD
    {
        Some(QueueAdd {
            sta_mask: le32(4),
            tid: b[8],
            flags: le32(12) as u16,
            size: 1u32.checked_shl(le32(16) + 3).unwrap_or(0),
            byte_cnt_addr: le64(20),
            tfdq_addr: le64(28),
        })
    } else {
        None
    }
}

/// `struct iwl_tx_queue_cfg_rsp`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueCfgRsp {
    /// `queue_number`.
    pub queue: u16,
    /// `flags`.
    pub flags: u16,
    /// `write_pointer`: the first TFD index to use.
    pub write_pointer: u16,
}

impl QueueCfgRsp {
    /// Decode; `None` unless exactly 8 bytes (`iwl_pcie_txq_alloc_response()`).
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        (b.len() == TX_QUEUE_CFG_RSP_SIZE).then(|| Self {
            queue: u16::from_le_bytes([b[0], b[1]]),
            flags: u16::from_le_bytes([b[2], b[3]]),
            write_pointer: u16::from_le_bytes([b[4], b[5]]),
        })
    }
    /// Encode (for models).
    #[must_use]
    pub const fn encode(&self) -> [u8; TX_QUEUE_CFG_RSP_SIZE] {
        let q = self.queue.to_le_bytes();
        let f = self.flags.to_le_bytes();
        let w = self.write_pointer.to_le_bytes();
        [q[0], q[1], f[0], f[1], w[0], w[1], 0, 0]
    }
}

// ---------------------------------------------------------------------
// The gen1 scheduler queue configuration (7000-9000, DQA)
// ---------------------------------------------------------------------

/// Size of `struct iwl_scd_txq_cfg_cmd`.
pub const SCD_TXQ_CFG_CMD_SIZE: usize = 12;
/// `SCD_CFG_DISABLE_QUEUE`.
pub const SCD_CFG_DISABLE_QUEUE: u8 = 0;
/// `SCD_CFG_ENABLE_QUEUE`.
pub const SCD_CFG_ENABLE_QUEUE: u8 = 1;
/// `IWL_MVM_TX_FIFO_CMD`: the FIFO the command queue is mapped to.
pub const IWL_MVM_TX_FIFO_CMD: u8 = 7;
/// `IWL_FRAME_LIMIT`.
pub const IWL_FRAME_LIMIT: u8 = 64;
/// `IWL_MAX_TID_COUNT`: the "no TID" value of a non-QoS queue.
pub const IWL_MAX_TID_COUNT: u8 = 8;

/// `struct iwl_scd_txq_cfg_cmd` (`SCD_QUEUE_CFG`, `iwl_mvm_enable_txq()`):
/// the op mode tells the firmware's scheduler about a hardware queue the
/// host has set up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScdTxqCfg {
    /// `sta_id`.
    pub sta_id: u8,
    /// `tid`.
    pub tid: u8,
    /// `scd_queue`: the hardware queue.
    pub scd_queue: u8,
    /// `action` (`SCD_CFG_ENABLE_QUEUE`, ...).
    pub action: u8,
    /// `aggregate`.
    pub aggregate: bool,
    /// `tx_fifo`.
    pub tx_fifo: u8,
    /// `window`: the frame limit.
    pub window: u8,
    /// `ssn`: the first sequence number.
    pub ssn: u16,
}

impl ScdTxqCfg {
    /// The command bytes (`token` 0).
    #[must_use]
    pub const fn encode(&self) -> [u8; SCD_TXQ_CFG_CMD_SIZE] {
        let s = self.ssn.to_le_bytes();
        [
            0,
            self.sta_id,
            self.tid,
            self.scd_queue,
            self.action,
            self.aggregate as u8,
            self.tx_fifo,
            self.window,
            s[0],
            s[1],
            0,
            0,
        ]
    }
    /// Decode (for models); `None` unless 12 bytes.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        (b.len() == SCD_TXQ_CFG_CMD_SIZE).then(|| Self {
            sta_id: b[1],
            tid: b[2],
            scd_queue: b[3],
            action: b[4],
            aggregate: b[5] != 0,
            tx_fifo: b[6],
            window: b[7],
            ssn: u16::from_le_bytes([b[8], b[9]]),
        })
    }
    /// The command id.
    #[must_use]
    pub const fn id() -> CmdId {
        CmdId::legacy(op::SCD_QUEUE_CFG)
    }
}

/// `iwl_trans_pcie_txq_enable()`'s scheduler workaround (`cfg == NULL`,
/// before 9000): moving the scheduler's write pointer by a multiple of
/// 0x40 gets it stuck, so the start is moved one on. Returns the sequence
/// number to start at and whether it moved.
#[must_use]
pub const fn scd_bug_ssn(mq_rx: bool, ssn: u16, write_ptr: u32) -> (u16, bool) {
    let bug = !mq_rx
        && (ssn as u32).wrapping_sub(write_ptr).trailing_zeros() >= 6
        && ssn as u32 != write_ptr;
    if bug {
        (ssn.wrapping_add(1), true)
    } else {
        (ssn, false)
    }
}

/// Offsets in `struct iwl_tx_cmd_v6` (`TX_CMD_API_S_VER_6`, the gen1 TX
/// command) of the fields the transport reads or fills
/// (`iwl_trans_pcie_tx()`, `iwl_txq_gen1_update_byte_cnt_tbl()`).
pub mod tx_cmd_v6 {
    /// `len`.
    pub const LEN: usize = 0;
    /// `tx_flags`.
    pub const TX_FLAGS: usize = 4;
    /// `scratch` (the bidirectional try/BT-kill counters).
    pub const SCRATCH: usize = 8;
    /// `sta_id`.
    pub const STA_ID: usize = 16;
    /// `sec_ctl`.
    pub const SEC_CTL: usize = 17;
    /// `dram_lsb_ptr`: the scratch area's bus address, low 32 bits.
    pub const DRAM_LSB_PTR: usize = 44;
    /// `dram_msb_ptr`: address bits 35:32.
    pub const DRAM_MSB_PTR: usize = 48;
    /// Size of the command before the 802.11 header.
    pub const SIZE: usize = 56;
    /// `TX_CMD_FLG_MH_PAD`: the driver padded the MAC header.
    pub const TX_CMD_FLG_MH_PAD: u32 = 1 << 20;
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn add_round_trips(sta in 0u32..32, tid in any::<u8>(), flags in any::<u16>(), shift in 3u32..17,
                           bc in any::<u64>(), tfdq in any::<u64>(), ver in prop::sample::select(std::vec![0u8, 3, 4])) {
            let q = QueueAdd { sta_mask: 1 << sta, tid, flags, size: 1 << shift, byte_cnt_addr: bc, tfdq_addr: tfdq };
            let (id, b, n) = encode_add(&q, ver).unwrap();
            let back = decode_add(id, &b[..n]).unwrap();
            let want = if ver == 0 { QueueAdd { flags: flags | TX_QUEUE_CFG_ENABLE_QUEUE, ..q } } else { q };
            prop_assert_eq!(back, want);
        }

        #[test]
        fn rsp_round_trips(q in any::<u16>(), f in any::<u16>(), w in any::<u16>()) {
            let r = QueueCfgRsp { queue: q, flags: f, write_pointer: w };
            prop_assert_eq!(QueueCfgRsp::decode(&r.encode()), Some(r));
        }
    }

    #[test]
    fn scd_cfg_layout_and_bug() {
        let c = ScdTxqCfg {
            sta_id: 1,
            tid: 2,
            scd_queue: 5,
            action: SCD_CFG_ENABLE_QUEUE,
            aggregate: false,
            tx_fifo: 3,
            window: 64,
            ssn: 0x1234,
        };
        assert_eq!(c.encode(), [0, 1, 2, 5, 1, 0, 3, 64, 0x34, 0x12, 0, 0]);
        assert_eq!(ScdTxqCfg::decode(&c.encode()), Some(c));
        // 7000/8000: a 0x40 step from the write pointer moves one on.
        assert_eq!(scd_bug_ssn(false, 0x40, 0), (0x41, true));
        assert_eq!(scd_bug_ssn(false, 0, 0), (0, false));
        assert_eq!(scd_bug_ssn(false, 0x41, 0), (0x41, false));
        assert_eq!(scd_bug_ssn(true, 0x40, 0), (0x40, false));
    }

    #[test]
    fn refused_versions() {
        let q = QueueAdd {
            sta_mask: 3,
            tid: 0,
            flags: 0,
            size: 256,
            byte_cnt_addr: 0,
            tfdq_addr: 0,
        };
        assert!(encode_add(&q, 0).is_none());
        assert!(encode_add(&q, 2).is_none());
        assert!(encode_add(&q, 3).is_some());
    }
}
