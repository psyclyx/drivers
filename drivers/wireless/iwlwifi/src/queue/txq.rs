//! A gen2 TX queue: the data path (`tx-gen2.c` `iwl_txq_gen2_tx()`,
//! `iwl_txq_gen2_build_tx()`, `iwl_pcie_gen2_update_byte_tbl()`,
//! `iwl_txq_inc_wr_ptr()`; `tx.c` `iwl_pcie_reclaim()`).
//!
//! The frame is opaque: the op mode's TX command (`struct iwl_tx_cmd`,
//! with the 802.11 header it carries) is copied into the slot's command
//! buffer, the payload goes out as the caller's [`Segment`]s, and the
//! firmware's TX response (op-mode data) names the sequence number to
//! reclaim up to.
//!
//! Three buffers: the TFD ring (`size` × 256), the command buffers
//! (`size` × [`TX_SLOT`]: the 20-byte first TB copy at 0, the device
//! command at 64) and the scheduler byte-count table. The queue number is
//! the firmware's: [`TxQueue::activate`] applies the allocation response.
//!
//! ## Memory ordering
//!
//! [`TxQueue::transmit`] writes and syncs the command, the TFD and the
//! byte-count entry, then issues [`Fence::DmaWrite`] before the
//! `HBUS_TARG_WRPTR` store.

use hw::{Barrier, DmaBuffer, Fence, Mmio, Segment};

use crate::error::{Error, Invalid};
use crate::family::{MacCfg, RxFormat};
use crate::queue::TfdPointers;
use crate::queue::cmdq::check_buffers;
use crate::regs::HBUS_TARG_WRPTR;
use crate::wire::cmd::{CMD_HEADER_LEN, IWL_FIRST_TB_SIZE, Seq, group, narrow_header, op};
use crate::wire::tfd::{
    IWL_TFH_NUM_TBS, TFD_SHIFT, TFD_SIZE, Tfd, byte_count_entry, byte_count_table_entries,
    crosses_4g_boundary,
};

/// Bytes of command buffer per slot.
pub const TX_SLOT: usize = 256;
/// Offset of the device command in a slot.
pub const TX_CMD_OFFSET: usize = 64;
/// The largest TX command (with its 802.11 header) a slot holds.
pub const TX_CMD_MAX: usize = TX_SLOT - TX_CMD_OFFSET - CMD_HEADER_LEN;
/// Slots `iwl_txq_gen2_tx()` keeps free: below 3 it queues the frame on
/// the overflow list instead of the ring.
pub const TX_RESERVE: u32 = 3;
/// The byte-count table must be 256-byte aligned (`dma_pool_create(...,
/// 256, 0)`).
pub const BC_ALIGN: u64 = 256;

/// Why a frame was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxError {
    /// Fewer than [`TX_RESERVE`] slots free: reclaim and retry (Linux stops
    /// the queue and holds the frame on its overflow list).
    RingFull {
        /// Slots free.
        free: u32,
    },
    /// The queue has no firmware queue number yet.
    NotActive,
    /// The frame or its parameters are invalid.
    Invalid(Invalid),
}

impl From<Invalid> for TxError {
    fn from(i: Invalid) -> Self {
        TxError::Invalid(i)
    }
}

impl From<TxError> for Error {
    fn from(e: TxError) -> Self {
        match e {
            TxError::RingFull { .. } | TxError::NotActive => Invalid::State.into(),
            TxError::Invalid(i) => i.into(),
        }
    }
}

/// What a transmit used, kept by the caller until reclaimed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxSlot {
    /// The ring slot.
    pub index: u32,
    /// The write pointer the TFD was published at.
    pub ptr: u32,
    /// The sequence written in the command header.
    pub seq: Seq,
}

/// A TX queue's movable state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxState {
    /// The firmware queue number, once allocated.
    pub qid: Option<u16>,
    /// `read_ptr`.
    pub read: u32,
    /// `write_ptr`.
    pub write: u32,
}

/// A gen2 TX queue: its rings, a register handle for its write pointer.
#[derive(Debug)]
pub struct TxQueue<M, D> {
    regs: M,
    tfds: D,
    cmds: D,
    bc: D,
    ptr: TfdPointers,
    qid: Option<u16>,
    bc_bytes_len: bool,
}

impl<M: Mmio, D: DmaBuffer> TxQueue<M, D> {
    /// Bytes of byte-count table a queue of `mac`'s family needs.
    #[must_use]
    pub const fn bc_bytes(mac: &MacCfg) -> usize {
        let rx = mac.info().rx;
        2 * byte_count_table_entries(
            matches!(rx, RxFormat::Td | RxFormat::TdBz),
            matches!(rx, RxFormat::TdBz),
        ) as usize
    }

    /// A queue of `size` entries (a power of two, 16 up to the byte-count
    /// table's entries) for a NIC of `mac`'s family. Touches no memory.
    pub fn new(regs: M, tfds: D, cmds: D, bc: D, size: u32, mac: &MacCfg) -> Result<Self, Error> {
        let entries = (Self::bc_bytes(mac) / 2) as u32;
        let max = mac.base.max_tfd_queue_size;
        if !size.is_power_of_two() || !(16..=entries.min(max)).contains(&size) {
            return Err(Invalid::QueueSize {
                size,
                min: 16,
                max: entries.min(max),
            }
            .into());
        }
        let ptr =
            TfdPointers::new(size, max, 0).ok_or(Invalid::QueueSize { size, min: 16, max })?;
        check_buffers(&tfds, &cmds, size, TX_SLOT)?;
        let need = Self::bc_bytes(mac);
        if bc.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: bc.len(),
            }
            .into());
        }
        if !bc.bus_addr().is_aligned(BC_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: BC_ALIGN }.into());
        }
        Ok(Self {
            regs,
            tfds,
            cmds,
            bc,
            ptr,
            qid: None,
            bc_bytes_len: matches!(mac.info().rx, RxFormat::Td | RxFormat::TdBz),
        })
    }

    /// Entries.
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.ptr.window()
    }
    /// The TFD ring's and the byte-count table's addresses (what the
    /// allocation command carries).
    #[must_use]
    pub fn addresses(&self) -> (u64, u64) {
        (self.tfds.bus_addr().0, self.bc.bus_addr().0)
    }
    /// The firmware queue number.
    #[must_use]
    pub const fn qid(&self) -> Option<u16> {
        self.qid
    }
    /// Frames in flight.
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.ptr.used()
    }
    /// Slots free.
    #[must_use]
    pub const fn space(&self) -> u32 {
        self.ptr.space()
    }

    /// `iwl_txq_init()`: empty, TFDs and byte counts zeroed and published.
    pub fn reset(&mut self) {
        self.qid = None;
        self.ptr.reset(0);
        let n = (self.ptr.window() as usize) << TFD_SHIFT;
        self.tfds.zero(0, n);
        self.tfds.sync_for_device(0, n);
        let n = self.bc.len();
        self.bc.zero(0, n);
        self.bc.sync_for_device(0, n);
    }

    /// `iwl_pcie_txq_alloc_response()`: the firmware gave this queue number
    /// `qid` and its first write pointer.
    pub fn activate(&mut self, qid: u16, write_pointer: u16) {
        self.qid = Some(qid);
        self.ptr.reset(u32::from(write_pointer));
    }

    /// `iwl_txq_gen2_tx()`: put one frame on the ring and ring its write
    /// pointer. `tx_cmd` is the op mode's TX command with the 802.11 header
    /// (copied; at most [`TX_CMD_MAX`] bytes), `byte_cnt` its `len` field
    /// (the byte-count table entry), `frags` the rest of the frame (mapped
    /// by the caller, kept until [`reclaim`](Self::reclaim) releases the
    /// slot). Synchronous, never waits.
    #[inline]
    pub fn transmit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        tx_cmd: &[u8],
        byte_cnt: u16,
        frags: &[Segment],
    ) -> Result<TxSlot, TxError> {
        let Some(qid) = self.qid else {
            return Err(TxError::NotActive);
        };
        if tx_cmd.len() > TX_CMD_MAX || CMD_HEADER_LEN + tx_cmd.len() < IWL_FIRST_TB_SIZE {
            return Err(Invalid::CommandTooLarge {
                len: tx_cmd.len(),
                max: TX_CMD_MAX,
            }
            .into());
        }
        if frags.len() > IWL_TFH_NUM_TBS - 2 {
            return Err(Invalid::TooManyTbs.into());
        }
        for s in frags {
            if crosses_4g_boundary(s.addr.0, s.len) || s.len > 0xFFFF {
                return Err(Invalid::Crosses4G {
                    addr: s.addr.0,
                    len: s.len,
                }
                .into());
            }
        }
        let free = self.ptr.space();
        if free < TX_RESERVE {
            return Err(TxError::RingFull { free });
        }
        let ptr = self.ptr.write();
        let idx = self.ptr.index(ptr);
        let slot = idx as usize;
        let seq = Seq::new(qid as u8, idx);
        let base = slot * TX_SLOT;

        let hdr = narrow_header(op::TX_CMD, group::LEGACY, seq);
        let len = CMD_HEADER_LEN + tx_cmd.len();
        self.cmds.write_bytes(base + TX_CMD_OFFSET, &hdr);
        self.cmds
            .write_bytes(base + TX_CMD_OFFSET + CMD_HEADER_LEN, tx_cmd);
        // tb1_len = ALIGN(len, 4): zero the pad so no stale byte goes out.
        let tb1_end = len.next_multiple_of(4);
        self.cmds.zero(base + TX_CMD_OFFSET + len, tb1_end - len);
        self.cmds.sync_for_device(base + TX_CMD_OFFSET, tb1_end);
        let mut first = [0u8; IWL_FIRST_TB_SIZE];
        first[..CMD_HEADER_LEN].copy_from_slice(&hdr);
        first[CMD_HEADER_LEN..].copy_from_slice(&tx_cmd[..IWL_FIRST_TB_SIZE - CMD_HEADER_LEN]);
        self.cmds.write_bytes(base, &first);
        self.cmds.sync_for_device(base, IWL_FIRST_TB_SIZE);

        let bus = self.cmds.bus_addr().0;
        let mut tfd = Tfd::new();
        let _ = tfd.push_tb(bus + base as u64, IWL_FIRST_TB_SIZE as u16, IWL_TFH_NUM_TBS);
        let _ = tfd.push_tb(
            bus + (base + TX_CMD_OFFSET + IWL_FIRST_TB_SIZE) as u64,
            (tb1_end - IWL_FIRST_TB_SIZE) as u16,
            IWL_TFH_NUM_TBS,
        );
        for s in frags {
            if s.len != 0 {
                let _ = tfd.push_tb(s.addr.0, s.len as u16, IWL_TFH_NUM_TBS);
            }
        }
        let off = slot << TFD_SHIFT;
        self.tfds.write_bytes(off, &tfd.0);
        self.tfds.sync_for_device(off, TFD_SIZE);

        let e = byte_count_entry(byte_cnt, tfd.num_tbs(), self.bc_bytes_len);
        self.bc.write_u16_le(slot * 2, e);
        self.bc.sync_for_device(slot * 2, 2);

        let _ = self.ptr.push();
        b.fence(Fence::DmaWrite);
        self.regs
            .write(HBUS_TARG_WRPTR, self.ptr.write() | (u32::from(qid) << 16));
        Ok(TxSlot {
            index: idx,
            ptr,
            seq,
        })
    }

    /// `iwl_pcie_reclaim()`: the firmware is done with every frame before
    /// sequence `ssn`. Returns the first slot released and how many, or
    /// `None` when `ssn` lies outside the frames in flight (Linux logs
    /// "out of range" and ignores it).
    #[inline]
    pub fn reclaim(&mut self, ssn: u16) -> Option<(u32, u32)> {
        let first = self.ptr.index(self.ptr.read());
        let n = self.ptr.reclaim_to(u32::from(ssn))?;
        Some((first, n))
    }

    /// The movable state.
    #[must_use]
    pub const fn state(&self) -> TxState {
        TxState {
            qid: self.qid,
            read: self.ptr.read(),
            write: self.ptr.write(),
        }
    }

    /// Put `state` back over this queue's memory (a queue moving between
    /// contexts). `false` (unchanged) if the pointers are impossible.
    pub fn restore(&mut self, state: TxState) -> bool {
        if !self.ptr.restore(state.read, state.write) {
            return false;
        }
        self.qid = state.qid;
        true
    }

    /// Give the TFD ring, command buffers and byte-count table back.
    pub fn into_buffers(self) -> (D, D, D) {
        (self.tfds, self.cmds, self.bc)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::family::{MAC_QU, MAC_TY};
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec;
    use std::vec::Vec;

    fn mk<'a>(
        mmio: &'a ArrayMmio<0x200>,
        mac: &MacCfg,
        size: u32,
    ) -> TxQueue<&'a ArrayMmio<0x200>, HostDma<Vec<u8>>> {
        TxQueue::new(
            mmio,
            HostDma::new(vec![0; size as usize * 256], BusAddr(0x10_0000)),
            HostDma::new(vec![0; size as usize * TX_SLOT], BusAddr(0x20_0000)),
            HostDma::new(
                vec![0; TxQueue::<&ArrayMmio<0x200>, HostDma<Vec<u8>>>::bc_bytes(mac)],
                BusAddr(0x30_0000),
            ),
            size,
            mac,
        )
        .unwrap()
    }

    #[test]
    fn transmit_and_reclaim() {
        let hal = NopHal::new();
        let mmio = ArrayMmio::<0x200>::new();
        let mut q = mk(&mmio, &MAC_TY, 64);
        let cmd = [0x5au8; 41];
        assert_eq!(q.transmit(&hal, &cmd, 100, &[]), Err(TxError::NotActive));
        q.activate(12, 60);
        let frag = Segment::new(BusAddr(0x9000_0000), 1400);
        let s = q.transmit(&hal, &cmd, 1500, &[frag]).unwrap();
        assert_eq!((s.index, s.ptr), (60, 60));
        assert_eq!(mmio.word(0x460), 0x3D | (0xC << 16));
        let t = Tfd(q.tfds.bytes()[60 * 256..61 * 256].try_into().unwrap());
        assert_eq!(t.num_tbs(), 3);
        // TB1: 4 + 41 = 45 bytes of command, padded to 48, minus TB0's 20.
        assert_eq!(t.tb(1).1, 28);
        assert_eq!(t.tb(2), (0x9000_0000, 1400));
        assert_eq!(q.bc.read_u16_le(120), 1500);
        for _ in 0..5 {
            q.transmit(&hal, &cmd, 100, &[]).unwrap();
        }
        assert_eq!(q.in_flight(), 6);
        // Frames 60..63, 0..1 sent; the firmware is done up to ssn 2.
        assert_eq!(q.reclaim(2), Some((60, 6)));
        assert_eq!(q.reclaim(9), None);
        assert_eq!(q.in_flight(), 0);
    }

    #[test]
    fn byte_count_units_follow_the_family() {
        let hal = NopHal::new();
        let mmio = ArrayMmio::<0x200>::new();
        let mut q = mk(&mmio, &MAC_QU, 64);
        q.activate(5, 0);
        q.transmit(&hal, &[0u8; 30], 101, &[]).unwrap();
        // 22000: dwords, rounded up.
        assert_eq!(q.bc.read_u16_le(0), 26);
    }

    #[test]
    fn ring_full_keeps_the_reserve() {
        let hal = NopHal::new();
        let mmio = ArrayMmio::<0x200>::new();
        let mut q = mk(&mmio, &MAC_TY, 16);
        q.activate(1, 0);
        for _ in 0..14 {
            q.transmit(&hal, &[0u8; 30], 10, &[]).unwrap();
        }
        assert_eq!(
            q.transmit(&hal, &[0u8; 30], 10, &[]),
            Err(TxError::RingFull { free: 2 })
        );
        let st = q.state();
        let mut back = mk(&mmio, &MAC_TY, 16);
        assert!(back.restore(st));
        assert_eq!(back.in_flight(), 14);
    }
}
