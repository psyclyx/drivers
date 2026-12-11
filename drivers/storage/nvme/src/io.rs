//! The data path: one I/O queue pair, owned exclusively by whoever submits
//! on it (NVMe base spec §7.2; Linux `nvme_queue_rq()`, `nvme_poll_cq()`,
//! `nvme_irq()`).
//!
//! An [`IoQueuePair`] is a submission queue, its completion queue, and a
//! handle to the register region for the two doorbells. It is the unit of
//! exclusive ownership: in a kernel there is one per CPU (or per hardware
//! context) and no lock is needed as long as the submitter and the
//! completion reaper agree on who holds `&mut` when. Everything here is
//! synchronous, `#[inline]`, never waits, never formats and never takes a
//! `Duration`.
//!
//! Command ids are the caller's. The caller keeps its own table from cid to
//! request (as blk-mq's tag set does) and may encode a generation counter in
//! the upper bits unless the controller has `SKIP_CID_GEN`; this type never
//! interprets a cid.
//!
//! Interrupts: the IRQ handler for the queue's vector calls
//! [`IoQueuePair::completions`] and drains the iterator (Linux `nvme_irq()`
//! is `nvme_poll_cq()`); a polled queue calls the same from its poll loop.
//! Masking a vector with `INTMS` only applies to pin and MSI interrupts;
//! with MSI-X the caller masks in the MSI-X table.

use hw::{Barrier, BusAddr, DmaBuffer, Mmio, Reg};

use crate::error::{Error, Invalid};
use crate::queue::{CompletionQueue, QueueFull, SubmissionQueue};
use crate::regs::{INTMC, INTMS, cq_head_doorbell, sq_tail_doorbell};
use crate::wire::{Sqe, Status};

/// What an I/O queue pair must know about the controller to be created:
/// obtained from [`Controller::geometry`](crate::ctrl::Controller::geometry)
/// once the controller is enabled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueGeometry {
    /// `CAP.DSTRD`: doorbells are `4 << dstrd` bytes apart.
    pub dstrd: u32,
    /// `log2` of the SQE size: 6, or 7 for `SQES_128_BYTES` controllers.
    pub sqe_shift: u8,
    /// Queue depth in entries, as the controller's `MQES` and quirks allow.
    pub depth: u32,
}

impl QueueGeometry {
    /// The same geometry with a smaller depth (never larger than the
    /// controller allows).
    #[must_use]
    pub fn with_depth(self, depth: u32) -> Self {
        Self {
            depth: depth.min(self.depth),
            ..self
        }
    }
    /// Bytes of submission queue memory needed.
    #[must_use]
    pub const fn sq_bytes(&self) -> usize {
        (self.depth as usize) << self.sqe_shift
    }
    /// Bytes of completion queue memory needed.
    #[must_use]
    pub const fn cq_bytes(&self) -> usize {
        (self.depth as usize) << crate::queue::CQE_SHIFT
    }
}

/// One completed command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// The caller's command id.
    pub cid: u16,
    /// Completion status.
    pub status: Status,
    /// Command specific result (CQE DW0).
    pub result: u32,
}

/// Everything about an [`IoQueuePair`] that is neither memory nor a
/// register handle: its identity, geometry and ring indices. `Copy`, so a
/// queue can move between contexts (another CPU, another process with its
/// own mapping of the BAR) with no driver involvement: take
/// [`IoQueuePair::state`] and [`IoQueuePair::into_buffers`] on one side,
/// [`IoQueuePair::from_parts`] on the other.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PairState {
    /// Queue identifier.
    pub qid: u16,
    /// Doorbell stride, entry size and depth.
    pub geometry: QueueGeometry,
    /// SQ head as last reported by `SQHD`.
    pub sq_head: u16,
    /// SQ tail last written to the doorbell.
    pub sq_rung: u16,
    /// SQ tail: the next slot to fill.
    pub sq_tail: u16,
    /// CQ head: the slot the next completion appears in.
    pub cq_head: u16,
    /// Phase the entry at `cq_head` must carry to be new.
    pub cq_phase: bool,
    /// Interrupt vector of the CQ; `None` for a polled queue.
    pub vector: Option<u16>,
    /// Has the controller been told about the pair?
    pub live: bool,
    /// Has a completion disagreed with the SQ (see [`IoQueuePair::is_desynced`])?
    pub desync: bool,
}
/// An I/O submission/completion queue pair.
pub struct IoQueuePair<M, D> {
    sq: SubmissionQueue<D>,
    cq: CompletionQueue<D>,
    regs: M,
    sq_db: Reg<u32>,
    cq_db: Reg<u32>,
    dstrd: u32,
    qid: u16,
    vector: Option<u16>,
    live: bool,
    desync: bool,
}

impl<M: Mmio, D: DmaBuffer> IoQueuePair<M, D> {
    /// Assemble a pair for queue id `qid` (1..) over caller-provided
    /// memory. `regs` is a handle to the controller's register region (the
    /// pair only touches its two doorbells). The pair is not usable until
    /// [`Controller::create_io_queue_pair`](crate::ctrl::Controller::create_io_queue_pair)
    /// has told the controller about it.
    pub fn new(
        qid: u16,
        sq_buf: D,
        cq_buf: D,
        regs: M,
        geometry: &QueueGeometry,
    ) -> Result<Self, Error> {
        if qid == 0 {
            return Err(Invalid::QueueId(qid).into());
        }
        Ok(Self {
            sq: SubmissionQueue::new(sq_buf, geometry.depth, geometry.sqe_shift)?,
            cq: CompletionQueue::new(cq_buf, geometry.depth)?,
            regs,
            sq_db: sq_tail_doorbell(qid, geometry.dstrd),
            cq_db: cq_head_doorbell(qid, geometry.dstrd),
            dstrd: geometry.dstrd,
            qid,
            vector: None,
            live: false,
            desync: false,
        })
    }

    /// Queue identifier.
    #[inline(always)]
    #[must_use]
    pub const fn qid(&self) -> u16 {
        self.qid
    }
    /// Depth in entries.
    #[inline(always)]
    #[must_use]
    pub const fn depth(&self) -> u32 {
        self.sq.depth()
    }
    /// Has the controller been told about this pair (and not told to
    /// delete it)?
    #[inline(always)]
    #[must_use]
    pub const fn is_live(&self) -> bool {
        self.live
    }
    /// Interrupt vector the CQ was created with; `None` for a polled queue.
    #[inline(always)]
    #[must_use]
    pub const fn vector(&self) -> Option<u16> {
        self.vector
    }
    /// Bus address of the submission queue.
    #[inline]
    #[must_use]
    pub fn sq_bus_addr(&self) -> BusAddr {
        self.sq.bus_addr()
    }
    /// Bus address of the completion queue.
    #[inline]
    #[must_use]
    pub fn cq_bus_addr(&self) -> BusAddr {
        self.cq.bus_addr()
    }
    /// Commands submitted whose slots the controller has not yet released.
    #[inline(always)]
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.sq.in_flight()
    }
    /// Commands that can be submitted before the queue is full.
    #[inline(always)]
    #[must_use]
    pub const fn free_slots(&self) -> u32 {
        self.sq.free()
    }

    /// Write `cmd` into the SQ and ring the doorbell: one 64-byte copy, a
    /// fence and one 32-bit store. Linux `nvme_queue_rq()` →
    /// `nvme_sq_copy_cmd()` + `nvme_write_sq_db(write_sq = true)`.
    #[inline]
    pub fn submit<B: Barrier + ?Sized>(&mut self, hal: &B, cmd: &Sqe) -> Result<(), QueueFull> {
        self.sq.push(cmd)?;
        self.sq.ring_doorbell(hal, &self.regs, self.sq_db);
        Ok(())
    }

    /// Write `cmd` into the SQ without ringing, for batching several
    /// commands under one doorbell write (Linux `nvme_queue_rqs()` +
    /// `nvme_commit_rqs()`). Follow with [`ring_doorbell`](Self::ring_doorbell).
    #[inline]
    pub fn push(&mut self, cmd: &Sqe) -> Result<(), QueueFull> {
        self.sq.push(cmd).map(|_| ())
    }

    /// Publish any pushed-but-unrung entries. No-op if there are none.
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized>(&mut self, hal: &B) {
        if self.sq.needs_doorbell() {
            self.sq.ring_doorbell(hal, &self.regs, self.sq_db);
        }
    }

    /// Is a completion waiting? One 16-bit load and a compare; what an IRQ
    /// handler checks before deciding the interrupt was for this queue
    /// (Linux `nvme_irq_check()`).
    #[inline(always)]
    #[must_use]
    pub fn has_completions(&self) -> bool {
        self.cq.has_pending()
    }

    /// Drain completions. Each item reclaims SQ slots from its `SQHD`;
    /// dropping the iterator rings the CQ head doorbell once if anything
    /// was consumed (Linux `nvme_poll_cq()`).
    #[inline]
    pub fn completions<'a, B: Barrier + ?Sized>(
        &'a mut self,
        hal: &'a B,
    ) -> Completions<'a, M, D, B> {
        Completions {
            q: self,
            hal,
            consumed: false,
        }
    }

    /// Has a completion carried an `SQID` or `SQHD` this pair cannot
    /// account for? The queue keeps working, but the controller and the
    /// host disagree about the SQ; Linux would log "invalid id completed".
    /// A reset clears it.
    #[inline]
    #[must_use]
    pub const fn is_desynced(&self) -> bool {
        self.desync
    }

    /// Reset ring state to empty (after the controller has been reset or
    /// the queues deleted). Does not touch the controller.
    pub fn reset(&mut self) {
        self.sq.reset();
        self.cq.reset();
        self.desync = false;
        self.live = false;
        self.vector = None;
    }

    pub(crate) fn activate(&mut self, vector: Option<u16>) {
        self.reset();
        self.live = true;
        self.vector = vector;
    }

    pub(crate) fn deactivate(&mut self) {
        self.live = false;
        self.vector = None;
    }

    /// The submission queue (for tests and models).
    pub fn sq(&self) -> &SubmissionQueue<D> {
        &self.sq
    }
    /// The completion queue (for tests and models).
    pub fn cq(&self) -> &CompletionQueue<D> {
        &self.cq
    }
    /// Mutable completion queue (a test device writes CQEs through it).
    pub fn cq_mut(&mut self) -> &mut CompletionQueue<D> {
        &mut self.cq
    }
    /// Give back the SQ and CQ memory (in that order). Delete the pair on
    /// the controller first ([`Controller::delete_io_queue_pair`](crate::ctrl::Controller::delete_io_queue_pair)):
    /// a live queue is the device's.
    pub fn into_buffers(self) -> (D, D) {
        (self.sq.into_buffer(), self.cq.into_buffer())
    }

    /// The pair's identity, geometry and ring indices (D5.7). Reads no
    /// memory and no register.
    #[must_use]
    pub fn state(&self) -> PairState {
        PairState {
            qid: self.qid,
            geometry: QueueGeometry {
                dstrd: self.dstrd,
                sqe_shift: self.sq.entry_shift(),
                depth: self.sq.depth(),
            },
            sq_head: self.sq.head(),
            sq_rung: self.sq.rung_tail(),
            sq_tail: self.sq.tail(),
            cq_head: self.cq.head(),
            cq_phase: self.cq.expected_phase(),
            vector: self.vector,
            live: self.live,
            desync: self.desync,
        }
    }

    /// Reassemble a pair from its memory, a register handle and a
    /// [`state`](Self::state) taken elsewhere. Touches neither the memory
    /// (a live queue's entries are the device's) nor a register. Fails as
    /// [`new`](Self::new) does, or with [`Invalid::QueueState`] when the
    /// indices are not ones a queue of that depth can be in.
    pub fn from_parts(sq_buf: D, cq_buf: D, regs: M, state: PairState) -> Result<Self, Error> {
        if state.qid == 0 {
            return Err(Invalid::QueueId(state.qid).into());
        }
        let g = &state.geometry;
        let mut sq = SubmissionQueue::new(sq_buf, g.depth, g.sqe_shift)?;
        let mut cq = CompletionQueue::attach(cq_buf, g.depth)?;
        if !sq.restore(state.sq_head, state.sq_rung, state.sq_tail)
            || !cq.restore(state.cq_head, state.cq_phase)
        {
            return Err(Invalid::QueueState.into());
        }
        Ok(Self {
            sq,
            cq,
            regs,
            sq_db: sq_tail_doorbell(state.qid, g.dstrd),
            cq_db: cq_head_doorbell(state.qid, g.dstrd),
            dstrd: g.dstrd,
            qid: state.qid,
            vector: state.vector,
            live: state.live,
            desync: state.desync,
        })
    }
}

/// Iterator over newly completed commands; see [`IoQueuePair::completions`].
pub struct Completions<'a, M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> {
    q: &'a mut IoQueuePair<M, D>,
    hal: &'a B,
    consumed: bool,
}

impl<M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> Iterator for Completions<'_, M, D, B> {
    type Item = Completion;

    #[inline]
    fn next(&mut self) -> Option<Completion> {
        let cqe = self.q.cq.pop(self.hal)?;
        self.consumed = true;
        if cqe.sq_id() != self.q.qid || !self.q.sq.reclaim(cqe.sq_head()) {
            self.q.desync = true;
        }
        Some(Completion {
            cid: cqe.cid(),
            status: cqe.status(),
            result: cqe.result(),
        })
    }
}

impl<M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> Drop for Completions<'_, M, D, B> {
    #[inline]
    fn drop(&mut self) {
        if self.consumed {
            self.q.cq.ring_doorbell(&self.q.regs, self.q.cq_db);
        }
    }
}

/// Mask interrupt `vector` (pin/MSI only): `INTMS` bit set.
#[inline]
pub fn mask_vector<M: Mmio>(regs: &M, vector: u32) {
    regs.write(INTMS, 1u32 << (vector & 31));
}

/// Unmask interrupt `vector` (pin/MSI only): `INTMC` bit set.
#[inline]
pub fn unmask_vector<M: Mmio>(regs: &M, vector: u32) {
    regs.write(INTMC, 1u32 << (vector & 31));
}
