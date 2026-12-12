//! Receive descriptors of the multi-queue RX (`pcie/internal.h`
//! `struct iwl_rx_transfer_desc`, `struct iwl_rx_completion_desc[_bz]`;
//! `iwl-fh.h` `struct iwl_rb_status`; `rx.c` `iwl_pcie_restock_bd()`,
//! `iwl_pcie_get_rxb()`, `iwl_get_closed_rb_stts()`).
//!
//! The host hands receive buffers (RBs) to the device through the *free*
//! ring; the device returns them, filled, through the *used* (completion)
//! ring and publishes how far it got in a status word. Every RB carries a
//! 12-bit id (the "vid", 1-based) that the used ring echoes.

use crate::family::RxFormat;

/// The largest RB id a 9000/22000 used descriptor can carry (12 bits).
pub const MAX_VID_MQ: u16 = 0x0FFF;
/// `IWL_RX_CD_FLAGS_FRAGMENTED`: the RB continues in the next one.
pub const IWL_RX_CD_FLAGS_FRAGMENTED: u8 = 1 << 0;
/// Size of `struct iwl_rx_completion_desc` (AX210).
pub const COMPLETION_DESC_SIZE: usize = 32;
/// Size of `struct iwl_rx_completion_desc_bz`.
pub const COMPLETION_DESC_BZ_SIZE: usize = 4;
/// Size of `struct iwl_rx_transfer_desc`.
pub const TRANSFER_DESC_SIZE: usize = 16;
/// Size of `struct iwl_rb_status`.
pub const RB_STATUS_SIZE: usize = 12;

/// `enum iwl_amsdu_size` as an RB size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RbSize {
    /// `IWL_AMSDU_2K`.
    K2,
    /// `IWL_AMSDU_4K` (Linux's default, `iwl_amsdu_size_to_rxb_size()`).
    K4,
    /// `IWL_AMSDU_8K`.
    K8,
    /// `IWL_AMSDU_12K` (a 16 KiB buffer).
    K12,
}

impl RbSize {
    /// `iwl_trans_get_rb_size()`: bytes per RB.
    #[must_use]
    pub const fn bytes(self) -> usize {
        match self {
            RbSize::K2 => 2 * 1024,
            RbSize::K4 => 4 * 1024,
            RbSize::K8 => 8 * 1024,
            RbSize::K12 => 16 * 1024,
        }
    }
    /// `IWL_CTXT_INFO_RB_SIZE_*` (`iwl_pcie_ctxt_info_init()`).
    #[must_use]
    pub const fn ctxt_info_code(self) -> u32 {
        match self {
            RbSize::K2 => 0x2,
            RbSize::K4 => 0x4,
            RbSize::K8 => 0x8,
            RbSize::K12 => 0xa,
        }
    }
    /// `IWL_PRPH_SCRATCH_RB_SIZE_*` control flags
    /// (`iwl_pcie_ctxt_info_v2_alloc()`).
    #[must_use]
    pub const fn prph_scratch_flags(self) -> u32 {
        const RB_SIZE_4K: u32 = 1 << 16;
        match self {
            RbSize::K2 => 0,
            RbSize::K4 => RB_SIZE_4K,
            RbSize::K8 => RB_SIZE_4K | (8 << 20),
            RbSize::K12 => RB_SIZE_4K | (10 << 20),
        }
    }
}

impl RxFormat {
    /// `iwl_pcie_free_bd_size()`.
    #[must_use]
    pub const fn free_desc_size(self) -> usize {
        match self {
            RxFormat::Legacy => 4,
            RxFormat::Mq => 8,
            RxFormat::Td | RxFormat::TdBz => TRANSFER_DESC_SIZE,
        }
    }
    /// `iwl_pcie_used_bd_size()`.
    #[must_use]
    pub const fn used_desc_size(self) -> usize {
        match self {
            RxFormat::Legacy | RxFormat::Mq => 4,
            RxFormat::Td => COMPLETION_DESC_SIZE,
            RxFormat::TdBz => COMPLETION_DESC_BZ_SIZE,
        }
    }
    /// `iwl_pcie_rb_stts_size()`.
    #[must_use]
    pub const fn status_size(self) -> usize {
        match self {
            RxFormat::Legacy | RxFormat::Mq => RB_STATUS_SIZE,
            RxFormat::Td | RxFormat::TdBz => 2,
        }
    }
    /// The alignment an RB's bus address needs: on 9000/22000 the low 12
    /// bits of a free descriptor carry the vid.
    #[must_use]
    pub const fn rb_align(self) -> u64 {
        match self {
            RxFormat::Legacy => 256,
            RxFormat::Mq => 4096,
            RxFormat::Td | RxFormat::TdBz => 1,
        }
    }
    /// Does one RB hold at most one packet (AX210 and later "cannot put
    /// multiple frames into the same buffer")?
    #[must_use]
    pub const fn one_packet_per_rb(self) -> bool {
        matches!(self, RxFormat::Td | RxFormat::TdBz)
    }

    /// `iwl_pcie_restock_bd()`: the free descriptor pointing at an RB at
    /// `addr` with id `vid`. Returns the bytes and how many are used.
    #[must_use]
    pub const fn free_desc(self, addr: u64, vid: u16) -> ([u8; TRANSFER_DESC_SIZE], usize) {
        let mut d = [0u8; TRANSFER_DESC_SIZE];
        match self {
            RxFormat::Td | RxFormat::TdBz => {
                let v = vid.to_le_bytes();
                d[0] = v[0];
                d[1] = v[1];
                let a = addr.to_le_bytes();
                let mut i = 0;
                while i < 8 {
                    d[8 + i] = a[i];
                    i += 1;
                }
                (d, TRANSFER_DESC_SIZE)
            }
            RxFormat::Mq => {
                let a = (addr | vid as u64).to_le_bytes();
                let mut i = 0;
                while i < 8 {
                    d[i] = a[i];
                    i += 1;
                }
                (d, 8)
            }
            RxFormat::Legacy => {
                let a = ((addr >> 8) as u32).to_le_bytes();
                d[0] = a[0];
                d[1] = a[1];
                d[2] = a[2];
                d[3] = a[3];
                (d, 4)
            }
        }
    }

    /// `iwl_pcie_get_rxb()`'s decode of a used descriptor: the vid and the
    /// "fragmented" flag. `bytes` holds at least
    /// [`used_desc_size`](Self::used_desc_size) bytes.
    #[must_use]
    pub fn used_desc(self, bytes: &[u8]) -> (u16, bool) {
        match self {
            RxFormat::Legacy | RxFormat::Mq => {
                let w = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
                ((w & 0x0FFF) as u16, false)
            }
            RxFormat::Td => (
                u16::from_le_bytes([bytes[4], bytes[5]]),
                bytes[6] & IWL_RX_CD_FLAGS_FRAGMENTED != 0,
            ),
            RxFormat::TdBz => (
                u16::from_le_bytes([bytes[0], bytes[1]]),
                bytes[2] & IWL_RX_CD_FLAGS_FRAGMENTED != 0,
            ),
        }
    }

    /// Encode a used descriptor (for models): the inverse of
    /// [`used_desc`](Self::used_desc).
    #[must_use]
    pub const fn encode_used(self, vid: u16, fragmented: bool) -> [u8; COMPLETION_DESC_SIZE] {
        let mut d = [0u8; COMPLETION_DESC_SIZE];
        let v = vid.to_le_bytes();
        let f = if fragmented {
            IWL_RX_CD_FLAGS_FRAGMENTED
        } else {
            0
        };
        match self {
            RxFormat::Legacy | RxFormat::Mq => {
                d[0] = v[0];
                d[1] = v[1] & 0x0F;
            }
            RxFormat::Td => {
                d[4] = v[0];
                d[5] = v[1];
                d[6] = f;
            }
            RxFormat::TdBz => {
                d[0] = v[0];
                d[1] = v[1];
                d[2] = f;
            }
        }
        d
    }

    /// `iwl_get_closed_rb_stts()`: the index the device has filled up to,
    /// from the status bytes.
    #[must_use]
    pub fn closed_rb(self, status: &[u8]) -> u16 {
        let v = u16::from_le_bytes([status[0], status[1]]);
        match self {
            RxFormat::Legacy | RxFormat::Mq => v & 0x0FFF,
            RxFormat::Td | RxFormat::TdBz => v,
        }
    }
}

impl RxFormat {
    /// Does the device return RBs through a used (completion) ring? The
    /// single-queue RX of 7000/8000 has none: the RB at a closed slot is
    /// the one the host posted there (`iwl_pcie_get_rxb()`: `rxq->queue[i]`).
    #[must_use]
    pub const fn has_used_ring(self) -> bool {
        !matches!(self, RxFormat::Legacy)
    }
}

/// The RB a single-queue free descriptor names: `desc` is `addr >> 8`
/// (`iwl_pcie_dma_addr2rbd_ptr()`); the RB is the `vid`th (1-based) of
/// `rbs` buffers of `rb_size` bytes from `pool`. `None` when the
/// descriptor names no RB of the pool.
#[must_use]
pub const fn legacy_desc_vid(desc: u32, pool: u64, rb_size: usize, rbs: u16) -> Option<u16> {
    let addr = (desc as u64) << 8;
    if addr < pool {
        return None;
    }
    let off = addr - pool;
    if !off.is_multiple_of(rb_size as u64) {
        return None;
    }
    let i = off / rb_size as u64;
    if i >= rbs as u64 {
        return None;
    }
    Some(i as u16 + 1)
}

/// `FH_MEM_RCSR_CHNL0_CONFIG_REG` as `iwl_pcie_rx_hw_init()` writes it:
/// DMA on, `IGNORE_RXF_EMPTY`, interrupt the host, the RB size, an RB
/// timeout of `RX_RB_TIMEOUT`, 256 RBDs. `None` for 2K RBs, which the
/// single-queue RX cannot do (Linux warns and uses 4K).
#[must_use]
pub const fn legacy_rx_config(rb: RbSize) -> Option<u32> {
    use crate::regs::{
        FH_RCSR_CHNL0_RX_CONFIG_IRQ_DEST_INT_HOST_VAL, FH_RCSR_CHNL0_RX_IGNORE_RXF_EMPTY,
        FH_RCSR_RX_CONFIG_CHNL_EN_ENABLE_VAL, FH_RCSR_RX_CONFIG_RBDCB_SIZE_POS,
        FH_RCSR_RX_CONFIG_REG_IRQ_RBTH_POS, RX_QUEUE_SIZE_LOG, RX_RB_TIMEOUT,
    };
    let size = match rb {
        RbSize::K2 => return None,
        // FH_RCSR_RX_CONFIG_REG_VAL_RB_SIZE_4K / _8K / _12K
        RbSize::K4 => 0,
        RbSize::K8 => 0x0001_0000,
        RbSize::K12 => 0x0002_0000,
    };
    Some(
        FH_RCSR_RX_CONFIG_CHNL_EN_ENABLE_VAL
            | FH_RCSR_CHNL0_RX_IGNORE_RXF_EMPTY
            | FH_RCSR_CHNL0_RX_CONFIG_IRQ_DEST_INT_HOST_VAL
            | size
            | (RX_RB_TIMEOUT << FH_RCSR_RX_CONFIG_REG_IRQ_RBTH_POS)
            | (RX_QUEUE_SIZE_LOG << FH_RCSR_RX_CONFIG_RBDCB_SIZE_POS),
    )
}

/// `RFH_RXF_DMA_CFG` as `iwl_pcie_rx_mq_hw_init()` writes it (9000): DMA
/// on, the RB size, minimum RB 4/8, drop frames too large, and the free
/// ring's size code (`log2(entries)`: Linux always has 512 and writes
/// `RFH_RXF_DMA_RBDCB_SIZE_512`).
#[must_use]
pub const fn rfh_dma_config(rb: RbSize, entries: u32) -> u32 {
    use crate::regs::prph::{
        RFH_DMA_EN_ENABLE_VAL, RFH_RXF_DMA_DROP_TOO_LARGE_MASK, RFH_RXF_DMA_MIN_RB_4_8,
        RFH_RXF_DMA_RB_SIZE_POS, RFH_RXF_DMA_RBDCB_SIZE_POS,
    };
    // RFH_RXF_DMA_RB_SIZE_2K / _4K / _8K / _12K
    let size: u32 = match rb {
        RbSize::K2 => 0x2,
        RbSize::K4 => 0x4,
        RbSize::K8 => 0x8,
        RbSize::K12 => 0x9,
    };
    RFH_DMA_EN_ENABLE_VAL
        | (size << RFH_RXF_DMA_RB_SIZE_POS)
        | RFH_RXF_DMA_MIN_RB_4_8
        | RFH_RXF_DMA_DROP_TOO_LARGE_MASK
        | (entries.ilog2() << RFH_RXF_DMA_RBDCB_SIZE_POS)
}

/// `RFH_GEN_CFG` as `iwl_pcie_rx_mq_hw_init()` writes it: DMA snooping,
/// default queue 0, 64-byte RB chunks on integrated parts and 128 on PCIe.
#[must_use]
pub const fn rfh_gen_config(integrated: bool) -> u32 {
    use crate::regs::prph::{
        RFH_GEN_CFG_RB_CHUNK_SIZE, RFH_GEN_CFG_RFH_DMA_SNOOP, RFH_GEN_CFG_SERVICE_DMA_SNOOP,
    };
    let chunk = if integrated {
        0
    } else {
        RFH_GEN_CFG_RB_CHUNK_SIZE
    };
    RFH_GEN_CFG_RFH_DMA_SNOOP | RFH_GEN_CFG_SERVICE_DMA_SNOOP | chunk
}

/// `iwl_rxq_space()`-style ring arithmetic: the RB slots from `read` up to
/// (excluding) `closed` on a ring of `size` (a power of two), as
/// `iwl_pcie_rx_handle()` walks them (`r &= queue_size - 1`).
#[must_use]
pub const fn closed_count(read: u32, closed: u32, size: u32) -> u32 {
    (closed & (size - 1)).wrapping_sub(read) & (size - 1)
}

/// The free-ring write index the device is told: `round_down(write, 8)`
/// (`iwl_pcie_rxq_inc_wr_ptr()`: "update in blocks of 8 only").
#[must_use]
pub const fn write_actual(write: u32) -> u32 {
    write & !7
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn configuration_words() {
        // ENABLE | IGNORE_RXF_EMPTY | INT_HOST | 4K | 0x11 << 4 | 8 << 20
        assert_eq!(legacy_rx_config(RbSize::K4), Some(0x8080_1114));
        assert_eq!(legacy_rx_config(RbSize::K8), Some(0x8081_1114));
        assert_eq!(legacy_rx_config(RbSize::K2), None);
        // RFH_DMA_EN | 4K | MIN_RB_4_8 | DROP_TOO_LARGE | RBDCB_SIZE_512
        assert_eq!(rfh_dma_config(RbSize::K4, 512), 0x8794_0000);
        assert_eq!(rfh_gen_config(false), 0x13);
        assert_eq!(rfh_gen_config(true), 0x3);
        assert_eq!(legacy_desc_vid(0x8000, 0x80_0000, 4096, 4), Some(1));
        assert_eq!(legacy_desc_vid(0x8030, 0x80_0000, 4096, 4), Some(4));
        assert_eq!(legacy_desc_vid(0x8040, 0x80_0000, 4096, 4), None);
        assert_eq!(legacy_desc_vid(0x8001, 0x80_0000, 4096, 4), None);
        assert_eq!(legacy_desc_vid(0x7fff, 0x80_0000, 4096, 4), None);
    }

    #[test]
    fn sizes_are_linuxs() {
        assert_eq!(RxFormat::Mq.free_desc_size(), 8);
        assert_eq!(RxFormat::Td.used_desc_size(), 32);
        assert_eq!(RxFormat::TdBz.used_desc_size(), 4);
        assert_eq!(RxFormat::Mq.status_size(), 12);
        assert_eq!(RxFormat::Td.status_size(), 2);
        assert_eq!(RbSize::K12.bytes(), 16384);
        assert_eq!(RbSize::K8.prph_scratch_flags(), (1 << 16) | (8 << 20));
        let (d, n) = RxFormat::Mq.free_desc(0x1234_5000, 7);
        assert_eq!(
            (u64::from_le_bytes(d[..8].try_into().unwrap()), n),
            (0x1234_5007, 8)
        );
        let (d, n) = RxFormat::Td.free_desc(0xdead_beef_0000, 0x321);
        assert_eq!((d[0], d[1], n), (0x21, 0x03, 16));
        assert_eq!(
            u64::from_le_bytes(d[8..].try_into().unwrap()),
            0xdead_beef_0000
        );
        assert_eq!(write_actual(13), 8);
        assert_eq!(closed_count(510, 3, 512), 5);
    }

    proptest! {
        #[test]
        fn used_descriptors_round_trip(vid in 1u16..=0x0FFF, frag in any::<bool>(), fmt in 0u8..3) {
            let f = [RxFormat::Mq, RxFormat::Td, RxFormat::TdBz][fmt as usize];
            let d = f.encode_used(vid, frag);
            let (v, fr) = f.used_desc(&d);
            prop_assert_eq!(v, vid);
            prop_assert_eq!(fr, frag && f.one_packet_per_rb());
        }

        #[test]
        fn closed_count_walks(read in 0u32..1024, n in 0u32..1024, shift in 1u32..11) {
            let size = 1u32 << shift;
            let read = read & (size - 1);
            let n = n % size;
            let closed = (read + n) & (size - 1);
            prop_assert_eq!(closed_count(read, closed, size), n);
            // Status bits above the ring size are ignored (the 9000 A0
            // wrap-around workaround).
            prop_assert_eq!(closed_count(read, closed | size, size), n);
        }
    }
}
