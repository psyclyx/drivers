//! Submission and completion queue state over device-shared memory
//! (NVMe base spec §4.1 "Submission Queue & Completion Queue Definition",
//! §4.6 "Completion Queue Entry", §7.2 "Command Submission and Completion
//! Mechanism"; Linux `struct nvme_queue`, `nvme_sq_copy_cmd()`,
//! `nvme_write_sq_db()`, `nvme_cqe_pending()`, `nvme_update_cq_head()`,
//! `nvme_ring_cq_doorbell()`).
//!
//! These two types are the shared core of the admin queue (owned by the
//! controller) and of every I/O queue pair (owned by whoever owns the pair).
//! They hold the ring indices and the `DmaBuffer`; the owner supplies the
//! doorbell register and the `Barrier`, because those are the
//! owner's.
//!
//! ## Memory ordering
//!
//! * Before a submission doorbell: the SQE bytes must be visible to the
//!   device, so [`SubmissionQueue::ring_doorbell`] issues
//!   [`Fence::DmaWrite`] (Linux relies on `writel()` ordering; on weakly
//!   ordered hosts this is `dma_wmb()`).
//! * After seeing a new phase bit: the rest of the entry must be read after
//!   the status word, so [`CompletionQueue::pop`] issues
//!   [`Fence::DmaRead`] between the two (Linux `dma_rmb()` in
//!   `nvme_poll_cq()`, "load-load control dependency between phase and the
//!   rest of the cqe requires a full read memory barrier").

use hw::{Barrier, BusAddr, DescRing, DmaBuffer, DynShift, Fence, Mmio, PhaseRing, Reg, Slot};

use crate::error::Invalid;
use crate::wire::{Cqe, Sqe};

/// Smallest legal queue depth (`NVME_PCI_MIN_QUEUE_SIZE`): one entry in
/// flight plus the empty slot that distinguishes full from empty (§4.1.3).
pub const MIN_QUEUE_DEPTH: u32 = 2;
/// Largest queue depth: the size fields are 16 bits, 0's based.
pub const MAX_QUEUE_DEPTH: u32 = 65536;
/// Admin queue depth Linux uses (`NVME_AQ_DEPTH`).
pub const ADMIN_QUEUE_DEPTH: u32 = 32;
/// `log2` of the standard SQE size (`NVME_NVM_IOSQES`).
pub const SQE_SHIFT: u8 = 6;
/// `log2` of the standard CQE size (`NVME_NVM_IOCQES`).
pub const CQE_SHIFT: u8 = 4;
/// Queue memory must be page aligned (§4.1: "memory page aligned"); 4 KiB
/// is the smallest page NVMe knows.
pub const QUEUE_ALIGN: u64 = 4096;

/// The submission queue has no free slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueFull;

/// Slots from `from` forward to `to` in a ring of `size`.
#[inline]
#[must_use]
pub const fn ring_distance(size: u32, from: u32, to: u32) -> u32 {
    if to >= from {
        to - from
    } else {
        size - from + to
    }
}

/// Are these submission-queue indices one a queue of `size` slots can be
/// in? All in range, and the rung tail lies on the way from the head to the
/// tail (entries are rung in the order they were pushed).
#[inline]
#[must_use]
pub const fn sq_indices_valid(size: u32, head: u32, rung: u32, tail: u32) -> bool {
    head < size
        && rung < size
        && tail < size
        && ring_distance(size, head, rung) <= ring_distance(size, head, tail)
}

/// A barrier for bookkeeping that publishes nothing.
struct NoBarrier;

impl Barrier for NoBarrier {
    #[inline(always)]
    fn fence(&self, _: Fence) {}
}

fn check_depth(depth: u32) -> Result<(), Invalid> {
    if (MIN_QUEUE_DEPTH..=MAX_QUEUE_DEPTH).contains(&depth) {
        Ok(())
    } else {
        Err(Invalid::QueueDepth {
            depth,
            min: MIN_QUEUE_DEPTH,
            max: MAX_QUEUE_DEPTH,
        })
    }
}

/// Host-produced, device-consumed ring of SQEs: a [`DescRing`] of
/// `1 << entry_shift`-byte entries whose tail register is the SQ doorbell.
///
/// `head` is learned from completions (`CQE.SQHD`), `tail` is advanced by
/// [`push`](Self::push) and published by [`ring_doorbell`](Self::ring_doorbell).
#[derive(Debug)]
pub struct SubmissionQueue<D> {
    ring: DescRing<D>,
}

impl<D: DmaBuffer> SubmissionQueue<D> {
    /// A queue of `depth` entries of `1 << entry_shift` bytes over `buf`.
    /// `entry_shift` is 6 except for Apple controllers with
    /// `NVME_QUIRK_128_BYTES_SQES` (7).
    pub fn new(buf: D, depth: u32, entry_shift: u8) -> Result<Self, Invalid> {
        check_depth(depth)?;
        Ok(Self {
            ring: DescRing::new(buf, depth, DynShift(entry_shift), QUEUE_ALIGN)?,
        })
    }

    /// Queue depth in entries.
    #[inline(always)]
    #[must_use]
    pub const fn depth(&self) -> u32 {
        self.ring.size()
    }
    /// Entry size shift.
    #[inline(always)]
    #[must_use]
    pub fn entry_shift(&self) -> u8 {
        self.ring.entry_shift()
    }
    /// Bus address of entry 0 (what goes in `ASQ` or Create I/O SQ).
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.ring.bus_addr()
    }
    /// Next slot to fill.
    #[inline(always)]
    #[must_use]
    pub const fn tail(&self) -> u16 {
        self.ring.tail().0 as u16
    }
    /// Oldest slot the controller has not yet reported consuming.
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> u16 {
        self.ring.head().0 as u16
    }
    /// Entries submitted and not yet reported consumed.
    #[inline(always)]
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.ring.len()
    }
    /// Entries that can still be pushed.
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Is the queue full?
    #[inline(always)]
    #[must_use]
    pub const fn is_full(&self) -> bool {
        self.ring.is_full()
    }

    /// Copy `sqe` into the tail slot and advance the tail. Does not ring
    /// the doorbell. Linux `nvme_sq_copy_cmd()`.
    #[inline]
    pub fn push(&mut self, sqe: &Sqe) -> Result<Slot, QueueFull> {
        self.ring.push(sqe.as_bytes()).ok_or(QueueFull)
    }

    /// Has the tail moved since the last doorbell write?
    #[inline(always)]
    #[must_use]
    pub const fn needs_doorbell(&self) -> bool {
        self.ring.needs_doorbell()
    }

    /// Publish the tail: fence, then one 32-bit store to the doorbell.
    /// Linux `nvme_write_sq_db()`: `writel(nvmeq->sq_tail, nvmeq->q_db)`.
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        hal: &B,
        mmio: &M,
        doorbell: Reg<u32>,
    ) {
        self.ring.ring_doorbell(hal, mmio, doorbell);
    }

    /// Record the controller's SQ head from a completion. Returns `false`
    /// (and leaves the queue unchanged) if `sq_head` is out of range, which
    /// means the completion is corrupt.
    #[inline(always)]
    #[must_use]
    pub fn reclaim(&mut self, sq_head: u16) -> bool {
        self.ring.set_head(u32::from(sq_head))
    }

    /// Back to empty with indices at 0 (after a controller reset or queue
    /// (re)creation). Linux `nvme_init_queue()`.
    pub fn reset(&mut self) {
        self.ring.reset();
    }

    /// The tail last written to the doorbell.
    #[inline(always)]
    #[must_use]
    pub const fn rung_tail(&self) -> u16 {
        self.ring.rung_tail().0 as u16
    }

    /// Put the indices back as [`head`](Self::head), [`rung_tail`](Self::rung_tail)
    /// and [`tail`](Self::tail) reported them (a queue moving between
    /// contexts). `false` (queue reset to empty) unless
    /// [`sq_indices_valid`] holds. Touches no memory and no register.
    pub fn restore(&mut self, head: u16, rung: u16, tail: u16) -> bool {
        self.ring.reset();
        let size = self.ring.size();
        let (head, rung, tail) = (u32::from(head), u32::from(rung), u32::from(tail));
        if !sq_indices_valid(size, head, rung, tail) {
            return false;
        }
        // `DescRing` is rebuilt the way it got there: slots claimed up to
        // the rung tail with the head at 0 (never full: rung < size), the
        // doorbell recorded without a store, then the head moved and the
        // unrung slots claimed (never full: head..tail holds < size).
        for _ in 0..rung {
            let _ = self.ring.claim();
        }
        self.ring.ring_doorbell_with(&NoBarrier, || {});
        let _ = self.ring.set_head(head);
        for _ in 0..ring_distance(size, rung, tail) {
            let _ = self.ring.claim();
        }
        true
    }

    /// The underlying buffer.
    pub fn buffer(&self) -> &D {
        self.ring.buffer()
    }
    /// Give the buffer back.
    pub fn into_buffer(self) -> D {
        self.ring.into_buffer()
    }
}

/// Device-produced, host-consumed ring of CQEs with phase-tag detection.
///
/// A fresh queue expects phase 1 (§4.6: the controller starts with phase
/// 1 after reset; Linux `nvmeq->cq_phase = 1`).
#[derive(Debug)]
pub struct CompletionQueue<D> {
    buf: D,
    ring: PhaseRing,
}

impl<D: DmaBuffer> CompletionQueue<D> {
    /// A queue of `depth` 16-byte entries over `buf`. The buffer is zeroed
    /// so stale phase bits cannot be mistaken for new entries.
    pub fn new(buf: D, depth: u32) -> Result<Self, Invalid> {
        let mut q = Self::attach(buf, depth)?;
        q.reset();
        Ok(q)
    }

    /// [`new`](Self::new) without zeroing: for memory that already holds a
    /// live queue (see [`restore`](Self::restore)).
    pub fn attach(buf: D, depth: u32) -> Result<Self, Invalid> {
        check_depth(depth)?;
        let need = (depth as usize) << CQE_SHIFT;
        if buf.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: buf.len(),
            });
        }
        if !buf.bus_addr().is_aligned(QUEUE_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: QUEUE_ALIGN });
        }
        Ok(Self {
            buf,
            ring: PhaseRing::new(depth, true),
        })
    }

    /// Queue depth in entries.
    #[inline(always)]
    #[must_use]
    pub const fn depth(&self) -> u32 {
        self.ring.size()
    }
    /// Bus address of entry 0 (what goes in `ACQ` or Create I/O CQ).
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// The slot the next completion will appear in.
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> u16 {
        self.ring.head().0 as u16
    }
    /// Phase a new entry at the head must carry.
    #[inline(always)]
    #[must_use]
    pub const fn expected_phase(&self) -> bool {
        self.ring.expected_phase()
    }

    /// Is there a new entry at the head? One 16-bit load and a compare.
    /// Linux `nvme_cqe_pending()`.
    #[inline(always)]
    #[must_use]
    pub fn has_pending(&self) -> bool {
        let off = self.ring.head().offset(Cqe::SIZE);
        self.buf
            .sync_for_cpu(off + crate::wire::cqe::offset::STATUS, 2);
        let w = self.buf.read_u16_le(off + crate::wire::cqe::offset::STATUS);
        self.ring.is_new(Cqe::phase_of(w))
    }

    /// Take the entry at the head if its phase marks it new. Fences between
    /// the phase check and the read of the rest of the entry.
    /// Linux `nvme_poll_cq()` loop body + `nvme_update_cq_head()`.
    #[inline]
    pub fn pop<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Cqe> {
        if !self.has_pending() {
            return None;
        }
        hal.fence(Fence::DmaRead);
        let off = self.ring.head().offset(Cqe::SIZE);
        self.buf.sync_for_cpu(off, Cqe::SIZE);
        let mut b = [0u8; Cqe::SIZE];
        self.buf.read_bytes(off, &mut b);
        self.ring.advance();
        Some(Cqe(b))
    }

    /// Tell the controller how far we have consumed: one 32-bit store.
    /// Linux `nvme_ring_cq_doorbell()`.
    #[inline]
    pub fn ring_doorbell<M: Mmio>(&self, mmio: &M, doorbell: Reg<u32>) {
        mmio.write(doorbell, self.ring.head().0);
    }

    /// Zero the entries and expect phase 1 at slot 0. Linux
    /// `nvme_init_queue()`: `memset(cqes, 0); cq_head = 0; cq_phase = 1`.
    pub fn reset(&mut self) {
        let len = (self.ring.size() as usize) << CQE_SHIFT;
        self.buf.zero(0, len);
        self.buf.sync_for_device(0, len);
        self.ring.reset(true);
    }

    /// Put the consumer state back as [`head`](Self::head) and
    /// [`expected_phase`](Self::expected_phase) reported it. `false` (queue
    /// state unchanged) if `head` is out of range. Touches no memory.
    pub fn restore(&mut self, head: u16, phase: bool) -> bool {
        if u32::from(head) >= self.ring.size() {
            return false;
        }
        self.ring.reset(phase);
        // Advancing from slot 0 to `head < size` never wraps, so the phase
        // stays the one given.
        for _ in 0..head {
            self.ring.advance();
        }
        true
    }

    /// The underlying buffer.
    pub fn buffer(&self) -> &D {
        &self.buf
    }
    /// Mutable access to the buffer (a device model in a test writes CQEs
    /// through this).
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.buf
    }
    /// Give the buffer back.
    pub fn into_buffer(self) -> D {
        self.buf
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::Status;
    use core::cell::Cell;
    use hw::ArrayMmio;
    use hw::dma::HostDma;
    use proptest::prelude::*;
    use std::vec;

    /// Counts fences: the data path's only effect besides memory and MMIO.
    struct TestHal {
        fences: Cell<u32>,
    }
    impl hw::Barrier for TestHal {
        fn fence(&self, _: Fence) {
            self.fences.set(self.fences.get() + 1);
        }
    }

    fn hal() -> TestHal {
        TestHal {
            fences: Cell::new(0),
        }
    }

    #[test]
    fn sq_push_ring_reclaim() {
        let hal = hal();
        let mmio = ArrayMmio::<1>::new();
        let db = Reg::<u32>::new(0);
        let mut sq =
            SubmissionQueue::new(HostDma::new(vec![0; 4 * 64], BusAddr(0x1000)), 4, SQE_SHIFT)
                .unwrap();
        assert_eq!(sq.free(), 3);
        for i in 0..3u16 {
            let s = sq.push(&Sqe::new(1).with_cid(i)).unwrap();
            assert_eq!(s.0, u32::from(i));
        }
        assert_eq!(sq.push(&Sqe::new(1)), Err(QueueFull));
        assert!(sq.needs_doorbell());
        sq.ring_doorbell(&hal, &mmio, db);
        assert_eq!(mmio.word(0), 3);
        assert_eq!(hal.fences.get(), 1);
        assert!(!sq.needs_doorbell());
        // the entry landed in memory
        assert_eq!(
            Sqe::from_bytes(&sq.buffer().bytes()[64..128])
                .unwrap()
                .cid(),
            1
        );
        assert!(sq.reclaim(2));
        assert_eq!(sq.in_flight(), 1);
        assert!(!sq.reclaim(4));
        assert_eq!(sq.in_flight(), 1);
        sq.reset();
        assert_eq!((sq.head(), sq.tail(), sq.in_flight()), (0, 0, 0));
    }

    #[test]
    fn sq_rejects_bad_buffers() {
        assert!(matches!(
            SubmissionQueue::new(HostDma::new(vec![0; 64], BusAddr(0x1000)), 4, SQE_SHIFT),
            Err(Invalid::BufferTooSmall {
                need: 256,
                have: 64
            })
        ));
        assert!(matches!(
            SubmissionQueue::new(HostDma::new(vec![0; 256], BusAddr(0x1010)), 4, SQE_SHIFT),
            Err(Invalid::BufferMisaligned { .. })
        ));
        assert!(matches!(
            SubmissionQueue::new(HostDma::new(vec![0; 256], BusAddr(0x1000)), 1, SQE_SHIFT),
            Err(Invalid::QueueDepth { .. })
        ));
    }

    #[test]
    fn cq_phase_detection_and_wrap() {
        let hal = hal();
        let mmio = ArrayMmio::<1>::new();
        let db = Reg::<u32>::new(0);
        let depth = 3u32;
        let mut cq =
            CompletionQueue::new(HostDma::new(vec![0xff; 3 * 16], BusAddr(0x2000)), depth).unwrap();
        // reset zeroed the memory: nothing pending despite 0xff fill
        assert!(!cq.has_pending());
        assert!(cq.pop(&hal).is_none());
        let mut phase = true;
        let mut tail = 0usize;
        for i in 0..10u16 {
            let e = Cqe::new(i, 0, 0, Status::SUCCESS, phase, 0);
            cq.buffer_mut().write_bytes(tail * 16, e.as_bytes());
            tail += 1;
            if tail == depth as usize {
                tail = 0;
                phase = !phase;
            }
            assert!(cq.has_pending());
            let got = cq.pop(&hal).unwrap();
            assert_eq!(got.cid(), i);
            assert!(!cq.has_pending(), "stale entry visible after pop at {i}");
            cq.ring_doorbell(&mmio, db);
            assert_eq!(mmio.word(0), u32::from((i + 1) % depth as u16));
        }
        assert_eq!(hal.fences.get(), 10);
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 4 } else { 128 }, failure_persistence: None, ..ProptestConfig::default() })]

        /// A device writing `n` completions in order with correct phase
        /// bits, interleaved with the host popping, never loses or
        /// duplicates an entry, for any depth and any interleaving.
        #[test]
        fn cq_matches_fifo_model(depth in 2u32..17, ops in prop::collection::vec(any::<bool>(), 0..200)) {
            let hal = hal();
            let mut cq = CompletionQueue::new(HostDma::new(vec![0; depth as usize * 16], BusAddr(0x2000)), depth).unwrap();
            let mut dev_tail = 0u32;
            let mut dev_phase = true;
            let mut written = 0u16;
            let mut read = 0u16;
            for produce in ops {
                if produce {
                    // device may only write while the queue is not full
                    if u32::from(written - read) < depth - 1 {
                        let e = Cqe::new(written, 0, 0, Status::SUCCESS, dev_phase, 0);
                        cq.buffer_mut().write_bytes(dev_tail as usize * 16, e.as_bytes());
                        dev_tail += 1;
                        if dev_tail == depth { dev_tail = 0; dev_phase = !dev_phase; }
                        written += 1;
                    }
                } else if let Some(e) = cq.pop(&hal) {
                    prop_assert_eq!(e.cid(), read);
                    read += 1;
                } else {
                    prop_assert_eq!(read, written);
                }
                prop_assert_eq!(cq.has_pending(), read != written);
            }
        }
    }

    proptest! {
        /// A submission queue driven by any push/ring/reclaim sequence and
        /// restored from its reported indices over the same memory behaves
        /// identically afterwards.
        #[test]
        fn sq_restore_matches_the_original(
            depth in 2u32..17,
            ops in prop::collection::vec(0u8..3, 0..120),
            heads in prop::collection::vec(any::<u16>(), 120),
        ) {
            let hal = hal();
            let mmio = ArrayMmio::<1>::new();
            let db = Reg::<u32>::new(0);
            let buf = || HostDma::new(vec![0; depth as usize * 64], BusAddr(0x1000));
            let mut sq = SubmissionQueue::new(buf(), depth, SQE_SHIFT).unwrap();
            for (op, h) in ops.iter().zip(&heads) {
                match op {
                    0 => { let _ = sq.push(&Sqe::new(1)); }
                    1 => sq.ring_doorbell(&hal, &mmio, db),
                    // The device reports a head between the old head and the rung tail.
                    _ => {
                        let span = ring_distance(depth, u32::from(sq.head()), u32::from(sq.rung_tail()));
                        let adv = u32::from(*h) % (span + 1);
                        let new = (u32::from(sq.head()) + adv) % depth;
                        prop_assert!(sq.reclaim(new as u16));
                    }
                }
            }
            let mut back = SubmissionQueue::new(buf(), depth, SQE_SHIFT).unwrap();
            prop_assert!(back.restore(sq.head(), sq.rung_tail(), sq.tail()));
            prop_assert_eq!(
                (back.head(), back.rung_tail(), back.tail(), back.in_flight(), back.needs_doorbell()),
                (sq.head(), sq.rung_tail(), sq.tail(), sq.in_flight(), sq.needs_doorbell())
            );
            // And continues the same way.
            prop_assert_eq!(back.push(&Sqe::new(1)).ok(), sq.push(&Sqe::new(1)).ok());
        }

        /// Restoring rejects (and empties) any triple the ring cannot be in.
        #[test]
        fn sq_restore_rejects_impossible_indices(depth in 2u32..17, h in 0u16..20, r in 0u16..20, t in 0u16..20) {
            let mut sq = SubmissionQueue::new(HostDma::new(vec![0; depth as usize * 64], BusAddr(0x1000)), depth, SQE_SHIFT).unwrap();
            let ok = sq.restore(h, r, t);
            prop_assert_eq!(ok, sq_indices_valid(depth, h.into(), r.into(), t.into()));
            if !ok {
                prop_assert_eq!((sq.head(), sq.tail(), sq.in_flight()), (0, 0, 0));
            }
        }

        /// A completion queue restored from `head`/`expected_phase` takes
        /// the same entries as the original.
        #[test]
        fn cq_restore_matches_the_original(depth in 2u32..17, n in 0u32..60) {
            let hal = hal();
            let mut cq = CompletionQueue::new(HostDma::new(vec![0; depth as usize * 16], BusAddr(0x2000)), depth).unwrap();
            let mut phase = true;
            for i in 0..n {
                let slot = (i % depth) as usize * 16;
                let st = crate::wire::cqe::offset::STATUS;
                cq.buffer_mut().write_u16_le(slot + st, u16::from(phase));
                prop_assert!(cq.pop(&hal).is_some());
                if (i + 1) % depth == 0 { phase = !phase; }
            }
            let mem = cq.into_buffer();
            let bytes = mem.bytes().to_vec();
            let mut back = CompletionQueue::attach(HostDma::new(bytes, BusAddr(0x2000)), depth).unwrap();
            prop_assert!(back.restore((n % depth) as u16, phase));
            prop_assert_eq!(back.head(), (n % depth) as u16);
            prop_assert_eq!(back.expected_phase(), phase);
            prop_assert!(!back.has_pending());
            prop_assert!(!back.restore(depth as u16, true));
        }
    }
}
