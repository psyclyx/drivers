//! Completion queues (Linux `cq.c`, `wq.c` `mlx5_cqwq_create()`, `wq.h`
//! `mlx5_cqwq_get_cqe()`, `mlx5_cqwq_update_db_record()`; `cq.h`
//! `mlx5_cq_arm()`; `en_main.c` `mlx5e_alloc_cq_common()`).
//!
//! A [`Cq`] owns its 64-byte entries and, right after them in the same
//! buffer, its doorbell record: `set_ci` (the consumer counter the
//! device may overwrite up to) then `arm` (the counter at which to raise
//! the next completion event). Linux allocates the record from a
//! separate pool; the device only needs its address (`dbr_addr`), so one
//! caller buffer carries both here.

use hw::{Barrier, DmaBuffer, Fence, Mmio};

use crate::error::Invalid;
use crate::regs::{ADAPTER_PAGE_SIZE, CQ_DOORBELL, UAR_PAGES, be_pair};
use crate::wire::commands::Pas;
use crate::wire::cqe::{CQE_SHIFT, CQE_SIZE, Cqe, OP_OWN, OP_OWN_INIT, cqe_is_sw};
use crate::wq::{arm_word, ci24};

/// Bytes reserved for a doorbell record after a ring.
pub const DBR_BYTES: usize = 64;
/// Offset of `arm` in a CQ doorbell record (`mcq->arm_db = db + 1`).
const ARM_DB: usize = 4;
/// Signature byte, which Linux sets to `0xff`
/// (`cqe->validity_iteration_count = 0xff`).
const VALIDITY: usize = 62;

/// One completion queue's host side.
#[derive(Debug)]
pub struct Cq<D> {
    buf: D,
    log_size: u8,
    cc: u32,
    arm_sn: u32,
    cqn: Option<u32>,
}

impl<D: DmaBuffer> Cq<D> {
    /// Bytes a CQ of `1 << log_size` entries needs: the ring and its
    /// doorbell record.
    #[must_use]
    pub const fn bytes(log_size: u8) -> usize {
        (CQE_SIZE << log_size) + DBR_BYTES
    }

    /// A CQ over `buf` (4 KiB aligned): every `op_own` invalid and owned
    /// by the device for the first pass, the doorbell record zero.
    pub fn new(buf: D, log_size: u8) -> Result<Self, Invalid> {
        let mut q = Self::attach(buf, log_size)?;
        q.reset();
        Ok(q)
    }

    /// A CQ over memory that already holds a live queue: created as
    /// `cqn`, at consumer counter `cc` and arm sequence `arm_sn`, as
    /// [`cqn`](Self::cqn), [`consumer_counter`](Self::consumer_counter)
    /// and [`arm_sn`](Self::arm_sn) reported (a queue moving between
    /// contexts). Touches no memory.
    pub fn from_parts(
        buf: D,
        log_size: u8,
        cqn: Option<u32>,
        cc: u32,
        arm_sn: u32,
    ) -> Result<Self, Invalid> {
        let mut q = Self::attach(buf, log_size)?;
        q.cqn = cqn;
        q.cc = cc;
        q.arm_sn = arm_sn;
        Ok(q)
    }

    fn attach(buf: D, log_size: u8) -> Result<Self, Invalid> {
        if log_size > 24 {
            return Err(Invalid::QueueSize {
                log: log_size,
                max: 24,
            });
        }
        let len = Self::bytes(log_size);
        if buf.len() < len {
            return Err(Invalid::BufferTooSmall {
                need: len,
                have: buf.len(),
            });
        }
        if !buf.bus_addr().is_aligned(ADAPTER_PAGE_SIZE as u64) {
            return Err(Invalid::BufferMisaligned {
                align: ADAPTER_PAGE_SIZE as u64,
            });
        }
        Ok(Self {
            buf,
            log_size,
            cc: 0,
            arm_sn: 0,
            cqn: None,
        })
    }

    /// Back to the state of a fresh CQ: entries invalid, counters and the
    /// doorbell record zero, not created.
    pub fn reset(&mut self) {
        let ring = CQE_SIZE << self.log_size;
        self.buf.zero(0, Self::bytes(self.log_size));
        for i in 0..1usize << self.log_size {
            let off = i << CQE_SHIFT;
            self.buf.write_u8(off + VALIDITY, 0xff);
            self.buf.write_u8(off + OP_OWN, OP_OWN_INIT);
        }
        self.buf.sync_for_device(0, ring + DBR_BYTES);
        self.cc = 0;
        self.arm_sn = 0;
        self.cqn = None;
    }

    /// `log2` of the entry count.
    #[must_use]
    pub const fn log_size(&self) -> u8 {
        self.log_size
    }
    /// The CQ number, once created.
    #[must_use]
    pub const fn cqn(&self) -> Option<u32> {
        self.cqn
    }
    /// The arm sequence number (completion events counted).
    #[must_use]
    pub const fn arm_sn(&self) -> u32 {
        self.arm_sn
    }
    /// The consumer counter.
    #[must_use]
    pub const fn consumer_counter(&self) -> u32 {
        self.cc
    }
    /// The pages CREATE_CQ lists (the ring only).
    #[must_use]
    pub fn pas(&self) -> Pas {
        Pas::covering(self.buf.bus_addr(), CQE_SIZE << self.log_size)
    }
    /// Bus address of the doorbell record (`dbr_addr`).
    #[must_use]
    pub fn dbr(&self) -> hw::BusAddr {
        self.buf.bus_addr_at(CQE_SIZE << self.log_size)
    }

    pub(crate) fn activate(&mut self, cqn: u32) {
        self.cqn = Some(cqn);
    }

    pub(crate) fn deactivate(&mut self) {
        self.cqn = None;
    }

    /// The next completion, if the device wrote one
    /// (`mlx5_cqwq_get_cqe()` + pop), read after the [`Fence::DmaRead`]
    /// that orders it after the ownership bit ("ensure cqe content is
    /// read after cqe ownership bit").
    #[inline]
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Cqe> {
        let off = ((self.cc & ((1 << self.log_size) - 1)) as usize) << CQE_SHIFT;
        self.buf.sync_for_cpu(off + OP_OWN, 1);
        let op_own = self.buf.read_u8(off + OP_OWN);
        if !cqe_is_sw(op_own, self.cc, u32::from(self.log_size)) {
            return None;
        }
        b.fence(Fence::DmaRead);
        self.buf.sync_for_cpu(off, CQE_SIZE);
        let mut e = [0u8; CQE_SIZE];
        self.buf.read_bytes(off, &mut e);
        self.cc = self.cc.wrapping_add(1);
        Some(Cqe::decode(&e))
    }

    /// Write the consumer counter to the doorbell record so the device
    /// may reuse the entries (`mlx5_cqwq_update_db_record()`).
    #[inline]
    pub fn update_ci(&mut self) {
        let at = CQE_SIZE << self.log_size;
        self.buf.write_u32_le(at, ci24(self.cc).to_be());
        self.buf.sync_for_device(at, 4);
    }

    /// Count a completion event for this CQ (`++cq->arm_sn` in
    /// `mlx5_eq_comp_int()`).
    #[inline]
    pub fn note_event(&mut self) {
        self.arm_sn = self.arm_sn.wrapping_add(1);
    }

    /// Ask for a completion event at the next CQE (`mlx5_cq_arm()` with
    /// `MLX5_CQ_DB_REQ_NOT`): the arm word into the doorbell record, a
    /// [`Fence::DmaWrite`] ("Make sure that the doorbell record in host
    /// memory is written before ringing the doorbell via PCI MMIO"), then
    /// one 64-bit store of the word and the CQ number to the UAR page.
    #[inline]
    pub fn arm<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, regs: &M, uar: u32) {
        let Some(cqn) = self.cqn else { return };
        let word = arm_word(self.arm_sn, false, self.cc);
        let at = (CQE_SIZE << self.log_size) + ARM_DB;
        self.buf.write_u32_le(at, word.to_be());
        self.buf.sync_for_device(at, 4);
        b.fence(Fence::DmaWrite);
        let page = uar as usize;
        if page < UAR_PAGES {
            regs.write(CQ_DOORBELL.at(page, ADAPTER_PAGE_SIZE), be_pair(word, cqn));
        }
    }

    /// Give back the memory.
    pub fn into_buffer(self) -> D {
        self.buf
    }

    /// The entry memory, for whatever stands in for the device (a
    /// benchmark writing completions).
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.buf
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::cqe::opcode;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec;

    #[test]
    fn polls_follow_the_owner_bit_across_wraps() {
        let mut cq = Cq::new(HostDma::new(vec![0u8; 4096], BusAddr(0x8000)), 2).unwrap();
        let hal = NopHal::new();
        assert!(cq.poll(&hal).is_none());
        for i in 0..9u32 {
            let e = Cqe {
                opcode: opcode::REQ,
                wqe_counter: i as u16,
                ..Cqe::default()
            };
            let off = ((i & 3) as usize) * 64;
            let owner = ((i >> 2) & 1) as u8;
            cq.buffer_mut().write_bytes(off, &e.encode(owner));
            assert_eq!(cq.poll(&hal).map(|c| c.wqe_counter), Some(i as u16));
            assert!(cq.poll(&hal).is_none());
        }
    }

    #[test]
    fn arm_writes_record_then_doorbell() {
        let mut cq = Cq::new(HostDma::new(vec![0u8; 4096], BusAddr(0x8000)), 2).unwrap();
        let regs = ArrayMmio::<0x1000>::new();
        cq.activate(0x42);
        cq.note_event();
        cq.arm(&NopHal::new(), &regs, 1);
        let word = 1 << 28;
        assert_eq!(regs.read32(0x1020).swap_bytes(), word);
        assert_eq!(regs.read32(0x1024).swap_bytes(), 0x42);
        let rec = cq.buffer_mut().read_u32_le(256 + 4);
        assert_eq!(rec.swap_bytes(), word);
    }
}
