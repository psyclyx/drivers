//! Queued invalidation (VT-d §6.5.2; Linux `dmar.c` `qi_submit_sync()`,
//! `qi_check_fault()`, `qi_drain_remaining_descs()`, `dmar_enable_qi()`).
//!
//! The invalidation queue is a host-produced ring of 128-bit descriptors
//! with a tail register (`IQT`) and a head the unit reports (`IQH`): a
//! [`hw::DescRing`]. [`InvQueue::submit`] writes a [`Flush`]'s descriptors
//! and an invalidation wait descriptor, then rings `IQT`; the wait
//! descriptor writes a sequence number to a status dword when every
//! descriptor before it has completed, and [`InvQueue::poll`] compares.
//! One status dword serves every submission: wait descriptors complete in
//! queue order, so a status at or past a ticket's number means that
//! ticket is done. (Linux keeps a status word per slot, because its
//! submitters run concurrently; here the queue is one value with one
//! owner.)
//!
//! Both primitives are sync and never wait; [`InvQueue::invalidate`] is
//! the `async` convenience: submit (waiting for room), then poll under
//! [`Timeouts::invalidation`](crate::ctrl::Timeouts::invalidation).

use hw::{Barrier, BusAddr, ConstShift, DescRing, Diag, DmaBuffer, Fence, Mmio, Sleep, Slot, wait};

use crate::ctrl::{Timeouts, Unit};
use crate::error::Wait;
use crate::error::{Error, Fault, Invalid, Result};
use crate::regs::{
    DMAR_FSTS_REG, DMAR_IQ_SHIFT, DMAR_IQER_REG, DMAR_IQH_REG, DMAR_IQT_REG, Fsts, Iqa, Iqer,
};
use crate::wire::caps::VTD_PAGE_SIZE;
use crate::wire::inv::{Desc, Drain, Flush};

/// Descriptors per 4 KiB page of queue (128-bit descriptors).
pub const DESCS_PER_PAGE: u32 = 256;
/// The largest `IQA.QS`: `2^7` pages.
pub const MAX_QS: u8 = 7;

/// A submission: what [`InvQueue::poll`] checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ticket {
    /// The wait descriptor's status data.
    pub seq: u32,
    first: u32,
    wait: u32,
}

/// A queue's indices and sequence, for moving it between contexts
/// ([`InvQueue::state`], [`InvQueue::from_parts`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueState {
    /// Oldest descriptor not known to be fetched.
    pub head: u32,
    /// Tail last written to `IQT`.
    pub rung: u32,
    /// Next slot to fill.
    pub tail: u32,
    /// Last sequence number issued.
    pub seq: u32,
}

/// The invalidation queue: its ring, its status dword and a register
/// handle for `IQT`, `IQH`, `FSTS` and `IQER`.
#[derive(Debug)]
pub struct InvQueue<M, D> {
    regs: M,
    ring: DescRing<D, ConstShift<4>>,
    status: D,
    qs: u8,
    seq: u32,
    drain: Drain,
    timeouts: Timeouts,
}

/// `IQA.QS` for a buffer of `len` bytes: the largest `qs <= 7` with
/// `4 KiB << qs <= len`, or `None` below one page.
#[must_use]
pub const fn queue_size_for(len: usize) -> Option<u8> {
    let pages = len / VTD_PAGE_SIZE as usize;
    if pages == 0 {
        return None;
    }
    let qs = (usize::BITS - 1 - pages.leading_zeros()) as u8;
    Some(if qs > MAX_QS { MAX_QS } else { qs })
}

/// Is `seq` complete when the status dword reads `status`? Sequence
/// numbers wrap; a status up to 2^31 ahead counts as past.
#[must_use]
pub const fn seq_done(status: u32, seq: u32) -> bool {
    status.wrapping_sub(seq).cast_signed() >= 0
}

impl<M: Mmio, D: DmaBuffer> InvQueue<M, D> {
    /// A queue over `ring` (4 KiB aligned; its largest power-of-two number
    /// of pages up to 128 is used, 256 descriptors each) reporting
    /// completion into the first dword of `status` (4-byte aligned).
    /// `regs` is the unit's register handle.
    pub fn new(regs: M, ring: D, mut status: D, unit: &Unit, timeouts: Timeouts) -> Result<Self> {
        let qs = queue_size_for(ring.len()).ok_or(Invalid::BufferTooSmall {
            need: VTD_PAGE_SIZE as usize,
            have: ring.len(),
        })?;
        if status.len() < 4 {
            return Err(Invalid::BufferTooSmall {
                need: 4,
                have: status.len(),
            }
            .into());
        }
        if !status.bus_addr().is_aligned(4) {
            return Err(Invalid::BufferMisaligned { align: 4 }.into());
        }
        let ring = DescRing::new(ring, DESCS_PER_PAGE << qs, ConstShift::<4>, VTD_PAGE_SIZE)
            .map_err(Invalid::from)?;
        status.write_u32_le(0, 0);
        status.sync_for_device(0, 4);
        Ok(Self {
            regs,
            ring,
            status,
            qs,
            seq: 0,
            drain: Drain::of(&unit.caps),
            timeouts,
        })
    }

    /// The `IQA` value that describes this queue (128-bit descriptors).
    #[must_use]
    pub fn iqa(&self) -> Iqa {
        Iqa(0)
            .with(Iqa::IQA, self.ring.bus_addr().0 >> 12)
            .with(Iqa::QS, u64::from(self.qs))
    }
    /// Number of descriptor slots.
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.ring.size()
    }
    /// Bus address of the status dword.
    #[must_use]
    pub fn status_addr(&self) -> BusAddr {
        self.status.bus_addr()
    }
    /// Indices back to 0 (the unit restarts at 0 when `QIE` is set, after
    /// `IQT` was written 0). The sequence carries on.
    pub fn reset(&mut self) {
        self.ring.reset();
    }

    /// The indices and sequence.
    #[must_use]
    pub fn state(&self) -> QueueState {
        QueueState {
            head: self.ring.head().0,
            rung: self.ring.rung_tail().0,
            tail: self.ring.tail().0,
            seq: self.seq,
        }
    }

    /// Rebuild a queue from its buffers and a [`state`](Self::state).
    pub fn from_parts(
        regs: M,
        ring: D,
        status: D,
        unit: &Unit,
        timeouts: Timeouts,
        state: QueueState,
    ) -> Result<Self> {
        let qs = queue_size_for(ring.len()).ok_or(Invalid::BufferTooSmall {
            need: VTD_PAGE_SIZE as usize,
            have: ring.len(),
        })?;
        let mut ring = DescRing::new(ring, DESCS_PER_PAGE << qs, ConstShift::<4>, VTD_PAGE_SIZE)
            .map_err(Invalid::from)?;
        if status.len() < 4 || !ring.restore(state.head, state.rung, state.tail) {
            return Err(Invalid::QueueState.into());
        }
        Ok(Self {
            regs,
            ring,
            status,
            qs,
            seq: state.seq,
            drain: Drain::of(&unit.caps),
            timeouts,
        })
    }

    /// Give back the ring and status buffers. Queued invalidation must be
    /// off.
    pub fn into_buffers(self) -> (D, D) {
        (self.ring.into_buffer(), self.status)
    }

    /// Learn how far the unit has fetched (`IQH`).
    fn refresh_head(&mut self) -> Result<()> {
        let iqh: u32 = self.regs.read(DMAR_IQH_REG);
        if iqh == u32::MAX {
            return Err(Error::Gone);
        }
        // An out-of-range head is a confused unit; the ring stays as it was.
        let _ = self.ring.set_head(iqh >> DMAR_IQ_SHIFT);
        Ok(())
    }

    /// Queue `flush`'s descriptors (context first, then IOTLB) and a wait
    /// descriptor, and ring `IQT` (a [`Fence::DmaWrite`] first). Never
    /// waits. The write-buffer flush of `flush` is a register operation
    /// and is not queued ([`Controller::invalidate_queued`](crate::ctrl::Controller::invalidate_queued)
    /// does it). A flush with nothing to queue still gets a wait
    /// descriptor (a barrier on everything queued before).
    ///
    /// [`Fault::QueueFull`] if the unit has not fetched enough to make room.
    pub fn submit<B: Barrier + ?Sized>(&mut self, b: &B, flush: &Flush) -> Result<Ticket> {
        let count = flush.descriptors(self.drain).count() as u32;
        if self.ring.free() < count + 1 {
            self.refresh_head()?;
            if self.ring.free() < count + 1 {
                return Err(Fault::QueueFull.into());
            }
        }
        let first = self.ring.tail().0;
        for d in flush.descriptors(self.drain) {
            let _ = self.ring.push(&d.to_bytes());
        }
        self.seq = self.seq.wrapping_add(1);
        let wait_desc = Desc::wait(self.status.bus_addr().0, self.seq);
        let wait = self.ring.tail().0;
        let _ = self.ring.push(&wait_desc.to_bytes());
        // IQT holds the tail index shifted by DMAR_IQ_SHIFT, not the index.
        let tail = self.ring.tail().0;
        let regs = &self.regs;
        self.ring.ring_doorbell_with(b, || {
            regs.write(DMAR_IQT_REG, tail << DMAR_IQ_SHIFT);
        });
        Ok(Ticket {
            seq: self.seq,
            first,
            wait,
        })
    }

    /// Has `t` completed? Reads the status dword; if not yet, checks
    /// `FSTS` for queue errors as Linux `qi_check_fault()` does:
    ///
    /// * `IQE` at a descriptor of this submission: the unit stopped there.
    ///   The rest of the submission is overwritten with fenced no-ops and
    ///   the wait descriptor rewritten (`qi_drain_remaining_descs()`), `IQE`
    ///   cleared so the unit resumes, and [`Fault::QueueError`] returned.
    /// * `ITE`: cleared, [`Fault::InvalidationTimeout`] (only device-TLB
    ///   invalidations time out; this driver issues none).
    /// * `ICE`: cleared; keep polling.
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B, t: Ticket) -> Result<bool> {
        self.status.sync_for_cpu(0, 4);
        let status = self.status.read_u32_le(0);
        if seq_done(status, t.seq) {
            b.fence(Fence::DmaRead);
            return Ok(true);
        }
        let fsts: Fsts = self.regs.read(DMAR_FSTS_REG);
        if fsts.is_gone() {
            return Err(Error::Gone);
        }
        if fsts.is_set(Fsts::IQE) {
            let head = self.regs.read(DMAR_IQH_REG) >> DMAR_IQ_SHIFT;
            let r = self.ring.ring();
            if head < r.size() && r.distance(t.first, head) <= r.distance(t.first, t.wait) {
                let iqer: Iqer = self.regs.read(DMAR_IQER_REG);
                self.drain_from(b, head, t);
                return Err(Fault::QueueError {
                    iqei: iqer.get(Iqer::IQEI) as u8,
                    head,
                }
                .into());
            }
        }
        if fsts.is_set(Fsts::ITE) {
            let iqer: Iqer = self.regs.read(DMAR_IQER_REG);
            self.regs.write(DMAR_FSTS_REG, Fsts(0).with(Fsts::ITE, 1));
            return Err(Fault::InvalidationTimeout {
                sid: iqer.get(Iqer::ITESID) as u16,
            }
            .into());
        }
        if fsts.is_set(Fsts::ICE) {
            self.regs.write(DMAR_FSTS_REG, Fsts(0).with(Fsts::ICE, 1));
        }
        Ok(false)
    }

    /// Linux `qi_drain_remaining_descs()`: no-ops from `head` to the wait
    /// descriptor, the wait descriptor again, a fence, then clear `IQE` so
    /// the unit fetches them.
    fn drain_from<B: Barrier + ?Sized>(&mut self, b: &B, head: u32, t: Ticket) {
        let mut i = head;
        while i != t.wait {
            self.ring.write(Slot(i), &Desc::nop().to_bytes());
            i = self.ring.ring().next(i);
        }
        let wait_desc = Desc::wait(self.status.bus_addr().0, t.seq);
        self.ring.write(Slot(t.wait), &wait_desc.to_bytes());
        b.fence(Fence::DmaWrite);
        self.regs.write(DMAR_FSTS_REG, Fsts(0).with(Fsts::IQE, 1));
    }

    /// Submit `flush` and wait for it (Linux `qi_submit_sync()`): room on
    /// the queue under [`Timeouts::invalidation`](crate::ctrl::Timeouts::invalidation)
    /// ([`Wait::QueueSpace`]), then the wait descriptor under the same bound
    /// ([`Wait::InvalidationWait`]).
    pub async fn invalidate<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        flush: Flush,
    ) -> Result<()> {
        let bound = self.timeouts.invalidation;
        let ticket = wait::until(hal, Wait::QueueSpace, bound, || {
            match self.submit(hal, &flush) {
                Err(Error::Device(Fault::QueueFull)) => None,
                r => Some(r),
            }
        })
        .await??;
        wait::until(
            hal,
            Wait::InvalidationWait { seq: ticket.seq },
            bound,
            || match self.poll(hal, ticket) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }
}
