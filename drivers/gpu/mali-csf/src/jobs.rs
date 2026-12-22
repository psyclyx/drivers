//! [`Jobs`]: a queue that the kernel fills. Optional.
//!
//! The hardware runs whatever is in the ring. For a user-mode driver that
//! fills it itself, this module has no part. For one that hands its command
//! streams to the kernel one by one, each job here becomes a fixed sequence:
//! flush the caches, call the user's stream, wait for everything it started,
//! then add 1 to a sync object. The ring is in the group's address space,
//! read-only there if the caller maps it so.
//!
//! # What a completion is worth
//!
//! The sync object must be writable through the group's address space, and
//! any stream in that space can write what it likes there. So the number in
//! it is a claim. It counts only up to what was issued, never backwards, and
//! only as far as the firmware's own `EXTRACT` says the queue has got: that
//! page is in the firmware's address space alone, out of the stream's reach.
//!
//! linux: `panthor_sched.c` `queue_run_job()`, `prepare_job_instrs()`,
//! `group_sync_upd_work()`

use crate::ctrl::Controller;
use crate::error::{Error, Invalid, Result};
use crate::fw::layout::LINE;
use crate::iface::StreamFeatures;
use crate::sched::{Groups, Handle, Queue};
use crate::wire::instr::{JOB_WORDS, Job, NOP, PER_LINE};
use gpu::{Observed, Point, Timeline};
use hw::ring::WordRing;
use hw::{Barrier, DmaBuffer, Fence, Mmio};

/// Bytes the sync object takes. It is alone in its cache lines, because the
/// GPU writes it whenever it likes.
pub const SYNC_BYTES: usize = LINE as usize;
const STATUS: usize = 8;

/// A user's command stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stream {
    /// Its address, 64-byte aligned.
    pub va: u64,
    /// Its length in bytes, a multiple of 8.
    pub len: u32,
}

/// A job that is over.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Done {
    /// Which.
    pub point: Point,
    /// It did not run to its end without error.
    pub failed: bool,
}

#[derive(Debug, Clone, Copy, Default)]
struct Record {
    /// Position in the ring where the job ends, in words.
    end: u64,
    failed: bool,
}

/// The ring and the books of one queue, with up to `J` jobs in flight.
#[derive(Debug)]
pub struct Jobs<D, const J: usize> {
    ring: WordRing<D, u64>,
    sync: D,
    sync_va: u64,
    line: Timeline<u64>,
    /// By number, modulo `J`.
    records: [Record; J],
    /// The last job reported.
    told: u64,
    registers: u8,
    scoreboards: u8,
}

impl<D: DmaBuffer, const J: usize> Jobs<D, J> {
    /// A ring of `size` bytes in `ring`, the same size as its [`Queue`]'s.
    /// `sync` is [`SYNC_BYTES`] long, aligned to as much and mapped uncached
    /// at `sync_va` in the group's space. `id` names the timeline.
    pub fn new(
        ring: D,
        size: u32,
        mut sync: D,
        sync_va: u64,
        id: u32,
        features: StreamFeatures,
    ) -> core::result::Result<Self, (Error, D, D)> {
        const { assert!(J > 0) };
        let registers = features.get(StreamFeatures::WORK_REGISTERS) + 1;
        let scoreboards = features.get(StreamFeatures::SCOREBOARDS);
        let line = SYNC_BYTES as u64;
        let good = (4..=255).contains(&registers)
            && registers.is_multiple_of(2)
            && (1..=16).contains(&scoreboards)
            && size.is_power_of_two()
            && size >= 0x1000
            && ring.len() >= size as usize
            && ring.bus_addr().is_aligned(0x1000)
            && sync.len() >= SYNC_BYTES
            && sync.bus_addr().is_aligned(line)
            && sync_va.is_multiple_of(line)
            && sync_va >> 48 == 0;
        if !good {
            return Err((Invalid::Queue.into(), ring, sync));
        }
        sync.zero(0, SYNC_BYTES);
        sync.sync_for_device(0, SYNC_BYTES);
        let ring =
            WordRing::new(ring, size / 8, 0x1000).unwrap_or_else(|_| unreachable!("checked above"));
        Ok(Self {
            ring,
            sync,
            sync_va,
            line: Timeline::new(id, 0),
            records: [Record::default(); J],
            told: 0,
            registers: registers as u8,
            scoreboards: scoreboards as u8,
        })
    }

    /// The job numbers.
    #[must_use]
    pub const fn timeline(&self) -> &Timeline<u64> {
        &self.line
    }

    /// Put a job in the ring and move `INSERT`.
    /// [`Controller::submit`] does this and rings the doorbell.
    pub(crate) fn push<B: Barrier>(
        &mut self,
        b: &B,
        queue: &mut Queue<D>,
        stream: Stream,
        flush_id: u32,
    ) -> Result<Point> {
        if !stream.va.is_multiple_of(64)
            || stream.va >> 48 != 0
            || stream.len == 0
            || !stream.len.is_multiple_of(8)
            || queue.size() != self.ring.size() * 8
        {
            return Err(Invalid::Queue.into());
        }
        if self.line.issued() - self.told >= J as u64 {
            return Err(Invalid::RingFull.into());
        }
        let job = Job {
            stream: stream.va,
            len: stream.len,
            flush_id,
            sync: self.sync_va,
        };
        let Some(mut batch) = self.ring.batch(JOB_WORDS) else {
            return Err(Invalid::RingFull.into());
        };
        batch.extend(job.encode(self.registers, self.scoreboards));
        batch.pad_to(PER_LINE, NOP);
        let end = batch.commit().ok_or(Invalid::RingFull)?;
        let point = self.line.issue().ok_or(Invalid::RingFull)?;
        self.records[(point.seqno % J as u64) as usize] = Record { end, failed: false };
        // INSERT counts bytes and never wraps.
        self.ring.publish(b, |tail| queue.publish(b, tail * 8));
        Ok(point)
    }

    /// The firmware reported a fault in this queue `at` a place: it is that
    /// job's. Pass on [`Report::Fault`](crate::sched::Report::Fault).
    ///
    /// linux: `cs_slot_process_fault_event_locked()`
    pub fn on_fault(&mut self, at: u64) {
        let at = at / 8;
        for n in self.line.done() + 1..=self.line.issued() {
            let r = &mut self.records[(n % J as u64) as usize];
            if at < r.end {
                r.failed = true;
                break;
            }
        }
    }

    /// Look how far the queue has got. Then ask [`next_done`](Self::next_done)
    /// until it has nothing more. An interrupt is a hint to call this, and a
    /// job that matters also has a deadline.
    pub fn poll<B: Barrier>(&mut self, b: &B, queue: &Queue<D>) -> Observed {
        self.sync.sync_for_cpu(0, 16);
        let claim = self.sync.read_u64_le(0);
        b.fence(Fence::DmaRead);
        let status = self.sync.read_u32_le(STATUS);
        if claim > self.line.issued() {
            return Observed::Implausible;
        }
        let passed = queue.extract() / 8;
        let mut upto = self.line.done();
        while upto < claim && self.records[((upto + 1) % J as u64) as usize].end <= passed {
            upto += 1;
        }
        let seen = self.line.observe(if claim < upto { claim } else { upto });
        if let Observed::Advanced(n) = seen {
            let r = &mut self.records[(n % J as u64) as usize];
            // The status is that of the last addition.
            r.failed |= status != 0 && n == claim;
            let _released = self.ring.release(r.end);
        }
        if claim < self.line.done() {
            return Observed::Implausible;
        }
        seen
    }

    /// The next finished job, oldest first, each exactly once.
    pub fn next_done(&mut self) -> Option<Done> {
        if self.told == self.line.done() {
            return None;
        }
        self.told += 1;
        Some(Done {
            point: Point {
                timeline: self.line.id(),
                seqno: self.told,
            },
            failed: self.records[(self.told % J as u64) as usize].failed,
        })
    }

    /// The group is over: whatever had not finished has failed.
    /// linux: `group_term_post_processing()`
    pub fn abandon(&mut self) {
        for n in self.line.done() + 1..=self.line.issued() {
            self.records[(n % J as u64) as usize].failed = true;
        }
        self.line.abandon();
    }

    /// Ring and sync object. The group must have been detached.
    pub fn into_buffers(self) -> (D, D) {
        (self.ring.into_buffer(), self.sync)
    }
}

impl<M: Mmio, D: DmaBuffer, const N: usize, const Q: usize> Controller<M, D, N, Q> {
    /// Submit a stream to queue `queue` of a group, which `jobs` fills.
    /// Everything the CPU wrote for the job must have been handed to the
    /// device. The flag asks for a [`tick`](Self::tick), as with
    /// [`kick`](Self::kick).
    #[inline]
    pub fn submit<B: Barrier, const G: usize, const J: usize>(
        &mut self,
        b: &B,
        groups: &mut Groups<D, Q, G>,
        group: Handle,
        queue: usize,
        jobs: &mut Jobs<D, J>,
        stream: Stream,
    ) -> Result<(Point, bool)> {
        self.running()?;
        if groups.get(group).is_some_and(|g| g.fault().is_some()) {
            return Err(Invalid::Handle.into());
        }
        b.fence(Fence::DmaWrite);
        let flush_id = self.latest_flush();
        let point = jobs.push(b, groups.queue_mut(group, queue)?, stream, flush_id)?;
        let tick = self.kick(b, groups, group, queue)?;
        Ok((point, tick))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use hw::NopHal;
    use hw::dma::HostDma;

    type Mem = HostDma<std::vec::Vec<u8>>;
    const JOB: u64 = JOB_WORDS as u64 * 8;

    fn dma(len: usize, at: u64) -> Mem {
        Mem::new(std::vec![0xaa; len], BusAddr(at))
    }
    fn features(registers: u32, scoreboards: u32) -> StreamFeatures {
        StreamFeatures(0)
            .with(StreamFeatures::WORK_REGISTERS, registers - 1)
            .with(StreamFeatures::SCOREBOARDS, scoreboards)
    }
    fn parts<const J: usize>() -> (Jobs<Mem, J>, Queue<Mem>) {
        let jobs = Jobs::new(
            dma(4096, 0x10_0000),
            4096,
            dma(128, 0x20_0000),
            0x7000_0000,
            3,
            features(96, 8),
        );
        let queue = Queue::new(dma(8192, 0x30_0000), 0x6000_0000, 4096, 0);
        (jobs.unwrap(), queue.unwrap())
    }
    const STREAM: Stream = Stream {
        va: 0x5000_0000,
        len: 64,
    };
    fn push<const J: usize>(j: &mut Jobs<Mem, J>, q: &mut Queue<Mem>) -> u64 {
        j.push(&NopHal::new(), q, STREAM, 0).unwrap().seqno
    }
    fn finish<const J: usize>(j: &mut Jobs<Mem, J>, n: u64, status: u32) {
        j.sync.write_u64_le(0, n);
        j.sync.write_u32_le(STATUS, status);
    }

    #[test]
    fn done_needs_both_witnesses() {
        let (mut j, mut q) = parts::<8>();
        let hal = NopHal::new();
        for n in 1..=3 {
            assert_eq!(push(&mut j, &mut q), n);
        }
        assert_eq!(q.insert(), 3 * JOB);
        assert_eq!(j.poll(&hal, &q), Observed::Unchanged);
        // A stream writes the number itself: nothing has been read yet.
        finish(&mut j, 3, 0);
        assert_eq!(j.poll(&hal, &q), Observed::Unchanged);
        assert_eq!(j.next_done(), None);
        // The queue has read two jobs, but only claims one.
        finish(&mut j, 1, 0);
        q.read_up_to(2 * JOB);
        assert_eq!(j.poll(&hal, &q), Observed::Advanced(1));
        finish(&mut j, 3, 0);
        assert_eq!(j.poll(&hal, &q), Observed::Advanced(2));
        q.read_up_to(3 * JOB);
        assert_eq!(j.poll(&hal, &q), Observed::Advanced(3));
        let told: std::vec::Vec<_> = core::iter::from_fn(|| j.next_done()).collect();
        assert_eq!(told.len(), 3);
        for (d, n) in told.iter().zip(1..) {
            assert_eq!((d.point.seqno, d.failed), (n, false));
        }
    }

    #[test]
    fn nonsense_changes_nothing() {
        let (mut j, mut q) = parts::<8>();
        let hal = NopHal::new();
        push(&mut j, &mut q);
        push(&mut j, &mut q);
        q.read_up_to(2 * JOB);
        finish(&mut j, u64::MAX, 0);
        assert_eq!(j.poll(&hal, &q), Observed::Implausible);
        finish(&mut j, 2, 0);
        assert_eq!(j.poll(&hal, &q), Observed::Advanced(2));
        finish(&mut j, 1, 0);
        assert_eq!(j.poll(&hal, &q), Observed::Implausible);
        assert_eq!(j.timeline().done(), 2);
    }

    #[test]
    fn a_fault_belongs_to_the_job_being_read() {
        let (mut j, mut q) = parts::<8>();
        let hal = NopHal::new();
        for _ in 0..3 {
            push(&mut j, &mut q);
        }
        j.on_fault(JOB + 5 * 8);
        q.read_up_to(3 * JOB);
        finish(&mut j, 3, 0);
        assert_eq!(j.poll(&hal, &q), Observed::Advanced(3));
        let failed: std::vec::Vec<_> = core::iter::from_fn(|| j.next_done())
            .map(|d| d.failed)
            .collect();
        assert_eq!(failed, [false, true, false]);
    }

    #[test]
    fn full_and_abandoned() {
        let (mut j, mut q) = parts::<2>();
        let hal = NopHal::new();
        push(&mut j, &mut q);
        push(&mut j, &mut q);
        let full = Err(Invalid::RingFull.into());
        assert_eq!(j.push(&hal, &mut q, STREAM, 0), full);
        q.read_up_to(JOB);
        finish(&mut j, 1, 0);
        assert_eq!(j.poll(&hal, &q), Observed::Advanced(1));
        // Room is made by telling, so that no record is overwritten.
        assert_eq!(j.push(&hal, &mut q, STREAM, 0), full);
        assert!(!j.next_done().unwrap().failed);
        push(&mut j, &mut q);
        j.abandon();
        assert!(j.next_done().unwrap().failed);
        assert!(j.next_done().unwrap().failed);
        assert_eq!(j.next_done(), None);
    }

    #[test]
    fn the_ring_wraps_and_never_overwrites() {
        let (mut j, mut q) = parts::<64>();
        let hal = NopHal::new();
        // 32 jobs of 16 words fit 512 words, less the one that stays free.
        for _ in 0..31 {
            push(&mut j, &mut q);
        }
        let full = Err(Invalid::RingFull.into());
        assert_eq!(j.push(&hal, &mut q, STREAM, 0), full);
        for n in 1..200u64 {
            q.read_up_to(n * JOB);
            finish(&mut j, n, 0);
            assert_eq!(j.poll(&hal, &q), Observed::Advanced(n));
            assert_eq!(j.next_done().unwrap().point.seqno, n);
            assert_eq!(push(&mut j, &mut q), n + 31);
            assert_eq!(q.insert(), (n + 31) * JOB);
        }
    }

    #[test]
    fn unsuitable_parts_come_back() {
        let make = |ring: usize, size, sync_at, va, f| {
            Jobs::<_, 4>::new(dma(ring, 0x10_0000), size, dma(128, sync_at), va, 0, f).is_ok()
        };
        let f = features(96, 8);
        assert!(make(4096, 4096, 0x2000, 0x1000, f));
        assert!(!make(4096, 8192, 0x2000, 0x1000, f));
        assert!(!make(8192, 6144, 0x2000, 0x1000, f));
        assert!(!make(4096, 4096, 0x2040, 0x1000, f));
        assert!(!make(4096, 4096, 0x2000, 0x1040, f));
        assert!(!make(4096, 4096, 0x2000, 0x1000, features(2, 8)));
        assert!(!make(4096, 4096, 0x2000, 0x1000, features(96, 0)));
    }
}
