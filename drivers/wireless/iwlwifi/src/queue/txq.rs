//! A TX queue: the data path of both transports (`tx-gen2.c`
//! `iwl_txq_gen2_tx()`, `iwl_txq_gen2_build_tx()`,
//! `iwl_pcie_gen2_update_byte_tbl()`, `iwl_txq_inc_wr_ptr()`; `tx.c`
//! `iwl_trans_pcie_tx()`, `iwl_txq_gen1_update_byte_cnt_tbl()`,
//! `iwl_pcie_txq_inc_wr_ptr()`, `iwl_pcie_reclaim()`).
//!
//! The frame is opaque: the op mode's TX command (`struct iwl_tx_cmd`,
//! with the 802.11 header it carries) is copied into the slot's command
//! buffer, the payload goes out as the caller's [`Segment`]s, and the
//! firmware's TX response (op-mode data) names the sequence number to
//! reclaim up to.
//!
//! Three buffers: the TFD ring ([`TfdFormat::ring_bytes`]), the command
//! buffers (`size` × [`TX_SLOT`]: the 20-byte first TB copy at 0, the
//! device command at 64) and the scheduler byte-count table. On 22000 and
//! later the queue number is the firmware's ([`TxQueue::activate`] applies
//! the allocation response); before, the host picks a hardware queue and
//! its byte-count table is that queue's 640 bytes of one table the
//! scheduler reads for every queue (`SCD_DRAM_BASE_ADDR`).
//!
//! On the gen1 transport [`TxQueue::transmit`] also fills the two fields
//! `iwl_trans_pcie_tx()` owns in `struct iwl_tx_cmd_v6` (the scratch
//! pointer, and `TX_CMD_FLG_MH_PAD` when it pads), takes the byte count's
//! station and cipher from the command, and [`TxQueue::reclaim`] marks the
//! freed slots' byte counts invalid.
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
use crate::queue::cmdq::{check_buffers, dma_ok, dma_refusal};
use crate::regs::HBUS_TARG_WRPTR;
use crate::wire::cmd::{CMD_HEADER_LEN, IWL_FIRST_TB_SIZE, Seq, group, narrow_header, op};
use crate::wire::tfd::{
    TFD_QUEUE_SIZE_BC_DUP, TFD_QUEUE_SIZE_MAX, TfdFormat, TfdImage, byte_count_entry,
    byte_count_entry_gen1, byte_count_invalid_gen1, byte_count_slots_gen1,
    byte_count_table_entries,
};
use crate::wire::txq::tx_cmd_v6;

/// Bytes of command buffer per slot.
pub const TX_SLOT: usize = 256;
/// Offset of the device command in a slot.
pub const TX_CMD_OFFSET: usize = 64;
/// The largest TX command (with its 802.11 header) a slot holds.
pub const TX_CMD_MAX: usize = TX_SLOT - TX_CMD_OFFSET - CMD_HEADER_LEN;
/// Slots `iwl_txq_gen2_tx()` keeps free: below 3 it queues the frame on
/// the overflow list instead of the ring.
pub const TX_RESERVE: u32 = 3;
/// The gen2 byte-count table must be 256-byte aligned (`dma_pool_create(...,
/// 256, 0)`).
pub const BC_ALIGN: u64 = 256;
/// A gen1 queue's byte-count table is its `txq_id × 640` bytes into the
/// scheduler's table, which is 1 KiB aligned: 128-byte aligned.
pub const BC_ALIGN_GEN1: u64 = 128;

/// Bytes of the scheduler's byte-count tables before 22000: one
/// `TFD_QUEUE_BC_SIZE` table per hardware queue (`iwl_pcie_tx_alloc()`'s
/// `scd_bc_tbls`).
#[must_use]
pub const fn scd_bc_tables_bytes(mac: &MacCfg) -> usize {
    mac.base.num_of_queues as usize * SCD_BC_TABLE_BYTES
}

/// Bytes of one queue's table in them (`BC_TABLE_SIZE`).
pub const SCD_BC_TABLE_BYTES: usize = 2 * (TFD_QUEUE_SIZE_MAX + TFD_QUEUE_SIZE_BC_DUP) as usize;

/// Where hardware queue `qid`'s table starts in them.
#[must_use]
pub const fn scd_bc_offset(qid: u16) -> usize {
    qid as usize * SCD_BC_TABLE_BYTES
}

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

/// A TX queue: its rings, a register handle for its write pointer.
#[derive(Debug)]
pub struct TxQueue<M, D> {
    regs: M,
    tfds: D,
    cmds: D,
    bc: D,
    ptr: TfdPointers,
    qid: Option<u16>,
    format: TfdFormat,
    bc_bytes_len: bool,
}

impl<M: Mmio, D: DmaBuffer> TxQueue<M, D> {
    /// Bytes of byte-count table a queue of `mac`'s family needs
    /// (`TFD_QUEUE_BC_SIZE` entries before AX210: 640 bytes).
    #[must_use]
    pub const fn bc_bytes(mac: &MacCfg) -> usize {
        let rx = mac.info().rx;
        2 * byte_count_table_entries(
            matches!(rx, RxFormat::Td | RxFormat::TdBz),
            matches!(rx, RxFormat::TdBz),
        ) as usize
    }
    /// Bytes of TFD ring a queue of `size` entries needs in `mac`'s
    /// family (256 × 128 before 22000, whatever the size).
    #[must_use]
    pub const fn tfd_bytes(mac: &MacCfg, size: u32) -> usize {
        mac.info().tfd.ring_bytes(size, mac.base.max_tfd_queue_size)
    }

    /// A queue of `size` entries (a power of two, 16 up to the byte-count
    /// table's entries, 256 before 22000) for a NIC of `mac`'s family.
    /// Touches no memory.
    pub fn new(regs: M, tfds: D, cmds: D, bc: D, size: u32, mac: &MacCfg) -> Result<Self, Error> {
        let format = mac.info().tfd;
        let max = mac.base.max_tfd_queue_size;
        let limit = match format {
            TfdFormat::Gen1 => TFD_QUEUE_SIZE_MAX,
            TfdFormat::Tfh => (Self::bc_bytes(mac) / 2) as u32,
        };
        if !size.is_power_of_two() || !(16..=limit.min(max)).contains(&size) {
            return Err(Invalid::QueueSize {
                size,
                min: 16,
                max: limit.min(max),
            }
            .into());
        }
        let ptr =
            TfdPointers::new(size, max, 0).ok_or(Invalid::QueueSize { size, min: 16, max })?;
        check_buffers(format, &tfds, &cmds, size, max, TX_SLOT)?;
        let need = Self::bc_bytes(mac);
        if bc.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: bc.len(),
            }
            .into());
        }
        let align = match format {
            TfdFormat::Gen1 => BC_ALIGN_GEN1,
            TfdFormat::Tfh => BC_ALIGN,
        };
        if !bc.bus_addr().is_aligned(align) {
            return Err(Invalid::BufferMisaligned { align }.into());
        }
        if !dma_ok(format, bc.bus_addr().0, need) {
            return Err(dma_refusal(format, bc.bus_addr().0, need).into());
        }
        Ok(Self {
            regs,
            tfds,
            cmds,
            bc,
            ptr,
            qid: None,
            format,
            bc_bytes_len: matches!(mac.info().rx, RxFormat::Td | RxFormat::TdBz),
        })
    }

    /// Entries.
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.ptr.window()
    }
    /// The TFD format.
    #[must_use]
    pub const fn format(&self) -> TfdFormat {
        self.format
    }
    /// The TFD ring's and the byte-count table's addresses (what the
    /// allocation command carries; on gen1 what `FH_MEM_CBBC_QUEUE` and the
    /// scheduler's table hold).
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
        let n = self.format.ring_bytes(self.ptr.window(), self.ptr.max());
        self.tfds.zero(0, n);
        self.tfds.sync_for_device(0, n);
        let n = self.bc.len();
        self.bc.zero(0, n);
        self.bc.sync_for_device(0, n);
    }

    /// `iwl_pcie_txq_alloc_response()` / `iwl_trans_pcie_txq_enable()`:
    /// this queue is number `qid` and its pointers start at
    /// `write_pointer`.
    pub fn activate(&mut self, qid: u16, write_pointer: u16) {
        self.qid = Some(qid);
        let start = match self.format {
            TfdFormat::Gen1 => u32::from(write_pointer & 0xff),
            TfdFormat::Tfh => u32::from(write_pointer),
        };
        self.ptr.reset(start);
    }

    /// `iwl_txq_gen2_tx()` / `iwl_trans_pcie_tx()`: put one frame on the
    /// ring and ring its write pointer. `tx_cmd` is the op mode's TX
    /// command with the 802.11 header (copied; at most [`TX_CMD_MAX`]
    /// bytes, and on the gen1 transport at least the 56 bytes of
    /// `struct iwl_tx_cmd_v6`), `byte_cnt` its `len` field (the byte-count
    /// table entry), `frags` the rest of the frame (mapped by the caller,
    /// kept until [`reclaim`](Self::reclaim) releases the slot).
    /// Synchronous, never waits.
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
        let gen1 = self.format == TfdFormat::Gen1;
        let min = if gen1 {
            tx_cmd_v6::SIZE
        } else {
            IWL_FIRST_TB_SIZE - CMD_HEADER_LEN
        };
        if tx_cmd.len() > TX_CMD_MAX || tx_cmd.len() < min {
            return Err(Invalid::CommandTooLarge {
                len: tx_cmd.len(),
                max: TX_CMD_MAX,
            }
            .into());
        }
        if frags.len() > self.format.max_tbs() - 2 {
            return Err(Invalid::TooManyTbs.into());
        }
        for s in frags {
            if !self.format.tb_ok(s.addr.0, s.len) {
                return Err(dma_refusal(self.format, s.addr.0, s.len as usize).into());
            }
        }
        let bc_entry = if gen1 {
            let sta = tx_cmd[tx_cmd_v6::STA_ID];
            let sec = tx_cmd[tx_cmd_v6::SEC_CTL];
            byte_count_entry_gen1(byte_cnt, sec, sta).ok_or(Invalid::ByteCount { len: byte_cnt })?
        } else {
            0
        };
        let free = self.ptr.space();
        if free < TX_RESERVE {
            return Err(TxError::RingFull { free });
        }
        let ptr = self.ptr.write();
        let idx = self.ptr.index(ptr);
        let slot = idx as usize;
        // gen1: INDEX_TO_SEQ(write_ptr); gen2: the slot.
        let seq = Seq::new(qid as u8, if gen1 { ptr } else { idx });
        let base = slot * TX_SLOT;
        let tb0_bus = self.cmds.bus_addr().0 + base as u64;

        // The device command: header, TX command, zero pad to a dword
        // (tb1_len = ALIGN(len, 4)).
        let len = CMD_HEADER_LEN + tx_cmd.len();
        let tb1_end = len.next_multiple_of(4);
        let mut cmd = [0u8; TX_SLOT - TX_CMD_OFFSET];
        cmd[..CMD_HEADER_LEN].copy_from_slice(&narrow_header(op::TX_CMD, group::LEGACY, seq));
        cmd[CMD_HEADER_LEN..len].copy_from_slice(tx_cmd);
        if gen1 {
            // iwl_trans_pcie_tx(): the scratch area's address, and the
            // padding flag ("Tell NIC about any 2-byte padding after MAC
            // header").
            let p = CMD_HEADER_LEN;
            let scratch = tb0_bus + (CMD_HEADER_LEN + tx_cmd_v6::SCRATCH) as u64;
            cmd[p + tx_cmd_v6::DRAM_LSB_PTR..p + tx_cmd_v6::DRAM_LSB_PTR + 4]
                .copy_from_slice(&(scratch as u32).to_le_bytes());
            cmd[p + tx_cmd_v6::DRAM_MSB_PTR] = ((scratch >> 32) & 0xF) as u8;
            if tb1_end != len {
                let f = p + tx_cmd_v6::TX_FLAGS;
                let flags = u32::from_le_bytes([cmd[f], cmd[f + 1], cmd[f + 2], cmd[f + 3]])
                    | tx_cmd_v6::TX_CMD_FLG_MH_PAD;
                cmd[f..f + 4].copy_from_slice(&flags.to_le_bytes());
            }
        }
        self.cmds.write_bytes(base + TX_CMD_OFFSET, &cmd[..tb1_end]);
        self.cmds.sync_for_device(base + TX_CMD_OFFSET, tb1_end);
        // TB0: the first bytes, copied last ("building the A-MSDU might
        // have changed this data, so memcpy it now").
        self.cmds.write_bytes(base, &cmd[..IWL_FIRST_TB_SIZE]);
        self.cmds.sync_for_device(base, IWL_FIRST_TB_SIZE);

        let mut tfd = TfdImage::new(self.format);
        let bus = self.cmds.bus_addr().0;
        let _ = tfd.push_tb(tb0_bus, IWL_FIRST_TB_SIZE as u16);
        let _ = tfd.push_tb(
            bus + (base + TX_CMD_OFFSET + IWL_FIRST_TB_SIZE) as u64,
            (tb1_end - IWL_FIRST_TB_SIZE) as u16,
        );
        for s in frags {
            if s.len != 0 {
                let _ = tfd.push_tb(s.addr.0, s.len as u16);
            }
        }
        let tsz = self.format.size();
        let off = self.format.ring_index(ptr, self.ptr.window()) as usize * tsz;
        self.tfds.write_bytes(off, tfd.as_bytes());
        self.tfds.sync_for_device(off, tsz);

        if gen1 {
            self.write_bc_gen1(ptr, bc_entry);
        } else {
            let e = byte_count_entry(byte_cnt, tfd.num_tbs(), self.bc_bytes_len);
            self.bc.write_u16_le(slot * 2, e);
            self.bc.sync_for_device(slot * 2, 2);
        }

        let _ = self.ptr.push();
        b.fence(Fence::DmaWrite);
        self.regs
            .write(HBUS_TARG_WRPTR, self.format.doorbell(qid, self.ptr.write()));
        Ok(TxSlot {
            index: idx,
            ptr,
            seq,
        })
    }

    /// One gen1 byte-count entry and its mirror.
    fn write_bc_gen1(&mut self, ptr: u32, e: u16) {
        let (i, dup) = byte_count_slots_gen1(ptr);
        self.bc.write_u16_le(i as usize * 2, e);
        self.bc.sync_for_device(i as usize * 2, 2);
        if let Some(j) = dup {
            self.bc.write_u16_le(j as usize * 2, e);
            self.bc.sync_for_device(j as usize * 2, 2);
        }
    }

    /// `iwl_pcie_reclaim()`: the firmware is done with every frame before
    /// sequence `ssn`. Returns the first slot released and how many, or
    /// `None` when `ssn` lies outside the frames in flight (Linux logs
    /// "out of range" and ignores it). On the gen1 transport each freed
    /// slot's byte count is marked invalid
    /// (`iwl_txq_gen1_inval_byte_cnt_tbl()`), and fenced (`b`) so no later
    /// register write overtakes it; the gen2 transport writes nothing.
    #[inline]
    pub fn reclaim<B: Barrier + ?Sized>(&mut self, b: &B, ssn: u16) -> Option<(u32, u32)> {
        let read = self.ptr.read();
        let first = self.ptr.index(read);
        let n = self.ptr.reclaim_to(u32::from(ssn))?;
        if self.format == TfdFormat::Gen1 {
            for k in 0..n {
                let p = (read + k) & (self.ptr.max() - 1);
                let sta_at = self.ptr.index(p) as usize * TX_SLOT
                    + TX_CMD_OFFSET
                    + CMD_HEADER_LEN
                    + tx_cmd_v6::STA_ID;
                self.cmds.sync_for_cpu(sta_at, 1);
                let sta = self.cmds.read_u8(sta_at);
                self.write_bc_gen1(p, byte_count_invalid_gen1(sta));
            }
            if n != 0 {
                b.fence(Fence::DmaWrite);
            }
        }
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
    use crate::family::{MAC_7000, MAC_9000, MAC_QU, MAC_TY};
    use crate::wire::tfd::{TFD_GEN1_SIZE, Tfd};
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
            HostDma::new(
                vec![0; TxQueue::<&ArrayMmio<0x200>, HostDma<Vec<u8>>>::tfd_bytes(mac, size)],
                BusAddr(0x10_0000),
            ),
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
        assert_eq!(q.reclaim(&hal, 2), Some((60, 6)));
        assert_eq!(q.reclaim(&hal, 9), None);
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

    /// gen1: 128-byte TFDs at the full pointer, `ptr | qid << 8`, the
    /// scratch pointer and pad flag filled in, the byte count (with its
    /// mirror) in dwords with the station, invalidated on reclaim.
    #[test]
    fn gen1_transmit_and_reclaim() {
        let hal = NopHal::new();
        let mmio = ArrayMmio::<0x200>::new();
        for mac in [&MAC_9000, &MAC_7000] {
            let mut q = mk(&mmio, mac, 256);
            assert_eq!(q.tfds.len(), 256 * TFD_GEN1_SIZE);
            q.activate(5, 0x1fe);
            // 56-byte TX command + a 26-byte header: 86 bytes with the
            // command header, padded to 88.
            let mut cmd = [0u8; 82];
            cmd[16] = 2; // sta_id
            cmd[17] = 2; // sec_ctl: CCM
            assert_eq!(
                q.transmit(&hal, &cmd[..40], 100, &[]),
                Err(TxError::Invalid(Invalid::CommandTooLarge {
                    len: 40,
                    max: TX_CMD_MAX
                }))
            );
            let s = q
                .transmit(&hal, &cmd, 1000, &[Segment::new(BusAddr(0x9000), 900)])
                .unwrap();
            assert_eq!((s.index, s.ptr), (0xfe, 0xfe));
            assert_eq!(s.seq, Seq::new(5, 0xfe));
            assert_eq!(mmio.word(0x460), 0xff | (5 << 8));
            let mut t = TfdImage::new(TfdFormat::Gen1);
            t.bytes[..128].copy_from_slice(&q.tfds.bytes()[0xfe * 128..0xff * 128]);
            assert_eq!(t.num_tbs(), 3);
            assert_eq!(t.tb(0), (0x20_0000 + 0xfe * 256, 20));
            assert_eq!(t.tb(1), (0x20_0000 + 0xfe * 256 + 64 + 20, 68));
            let c = &q.cmds.bytes()[0xfe * 256 + 64..0xfe * 256 + 64 + 88];
            // MH_PAD in tx_flags, the scratch address at dram_lsb_ptr.
            assert_eq!(u32::from_le_bytes(c[8..12].try_into().unwrap()), 1 << 20);
            assert_eq!(
                u32::from_le_bytes(c[48..52].try_into().unwrap()),
                0x20_0000 + 0xfe * 256 + 12
            );
            // (1000 + 8 + 8) / 4 = 254 dwords, station 2.
            assert_eq!(q.bc.read_u16_le(0xfe * 2), 0xfe | (2 << 12));
            let s2 = q.transmit(&hal, &cmd, 10, &[]).unwrap();
            assert_eq!(s2.ptr, 0xff);
            let s3 = q.transmit(&hal, &cmd, 10, &[]).unwrap();
            assert_eq!(s3.ptr, 0);
            // Slot 0 is mirrored past 256.
            assert_eq!(q.bc.read_u16_le(0), q.bc.read_u16_le(512));
            assert_eq!(q.reclaim(&hal, 1), Some((0xfe, 3)));
            assert_eq!(q.bc.read_u16_le(0xfe * 2), 0x2001);
            assert_eq!(q.bc.read_u16_le(512), 0x2001);
            // 36-bit DMA.
            assert!(matches!(
                q.transmit(
                    &hal,
                    &cmd,
                    10,
                    &[Segment::new(BusAddr(0xF_FFFF_FF00), 0x200)]
                ),
                Err(TxError::Invalid(Invalid::AddressBits { .. }))
            ));
        }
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
