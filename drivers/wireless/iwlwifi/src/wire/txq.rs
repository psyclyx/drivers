//! TX queue allocation commands (`fw/api/txq.h` `struct
//! iwl_tx_queue_cfg_cmd`/`_rsp`, `fw/api/datapath.h` `struct
//! iwl_scd_queue_cfg_cmd`; sent by `iwl_txq_dyn_alloc()`).
//!
//! On the gen2 transport the firmware owns TX queue numbering: the host
//! allocates the TFD ring and byte-count table, sends their addresses, and
//! the response names the queue and the write pointer to start from.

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
