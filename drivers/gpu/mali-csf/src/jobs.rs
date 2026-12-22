//! [`Jobs`]: a queue that the kernel fills. Optional.
//!
//! The hardware runs whatever is in the ring. For a user-mode driver that
//! fills it itself, this module has no part. For one that hands its command
//! streams to the kernel one by one, each job here becomes a fixed sequence:
//! flush the caches, call the user's stream, wait for everything it started,
//! then add 1 to a sync object. The ring is in the group's address space,
//! read-only there if the caller maps it so.
//!
//! Every job in flight has a sync object of its own, unlike in Linux, which
//! has one per queue. The error state that the addition stores beside the
//! number is then about this job and no other, however late anyone looks. By
//! the time `CS_FAULT` reaches the host the queue may be jobs further on.
//!
//! # What a completion is worth
//!
//! The sync objects must be writable through the group's address space, and
//! any stream in that space can write what it likes there. So what they say
//! is a claim. It counts only as far as the firmware's own `EXTRACT` says
//! the queue has got: that page is in the firmware's address space alone, out
//! of the stream's reach.
//!
//! The two do not come together. The firmware interrupts when it executes the
//! addition, and says how far it has read when it likes: kbase has to ring a
//! doorbell to find out. So a job counts as soon as the addition has been
//! read, and one that has signalled but is not confirmed is asked about.
//! [`Controller::poll_jobs`] does all of that; its answer says when to call
//! again.
//!
//! A completion says that the stream has ended, not that the CPU can see what
//! it wrote. Results in memory that the GPU caches stay in its caches until
//! something flushes them, and nothing here does after the stream: the flush
//! at the start of a job is for what the job reads. A stream whose results
//! the CPU is to read ends with a flush of its own (`CACHE_FLUSH2`, then a
//! wait for its scoreboard entry), as with Linux.
//!
//! linux: `panthor_sched.c` `queue_run_job()`, `prepare_job_instrs()`,
//! `group_sync_upd_work()`; kbase `kbase_csf_csg_update_status()`

use crate::ctrl::Controller;
use crate::error::{Error, Invalid, Result};
use crate::fw::layout::LINE;
use crate::iface::StreamFeatures;
use crate::sched::{Groups, Handle, Phase, Queue};
use crate::wire::instr::{JOB_SIGNALLED, JOB_WORDS, Job, NOP, PER_LINE};
use gpu::{Observed, Point, Timeline};
use hw::hal::Clock;
use hw::ring::WordRing;
use hw::{Barrier, DmaBuffer, Fence, Instant, Mmio};

/// Bytes of a sync object. It is alone in its cache lines: this side clears
/// it before a job, the GPU writes it at the end.
/// linux: `struct panthor_syncobj_64b`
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

/// What [`Controller::poll_jobs`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "`tick` asks for a call to Controller::tick"]
pub struct Progress {
    /// Jobs ended: ask [`Jobs::next_done`] until it has nothing more.
    pub done: bool,
    /// A job says that it is over, and the firmware has yet to confirm it.
    /// It has been asked. Call [`Controller::tick`] now: it knows when to look
    /// again, and says so with [`Seen::sync`](crate::sched::Seen::sync).
    pub tick: bool,
}

#[derive(Debug, Clone, Copy, Default)]
struct Record {
    /// Position in the ring after the addition that ends the job, in words.
    signalled: u64,
    /// Position after the whole job.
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
    /// Where the last finished job ends in the ring.
    past: u64,
    /// The next job has signalled, but its end has not been read as far as
    /// anyone knows, since then.
    behind: bool,
    since: Option<Instant>,
    /// When to ask the firmware again.
    ask_at: Instant,
    registers: u8,
    scoreboards: u8,
}

impl<D: DmaBuffer, const J: usize> Jobs<D, J> {
    /// A ring of `size` bytes in `ring`, the same size as its [`Queue`]'s.
    /// `sync` has [`SYNC_BYTES`] for each of the `J` jobs, is aligned to as
    /// much and mapped uncached at `sync_va` in the group's space. `id` names
    /// the timeline.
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
            && sync.len() >= J * SYNC_BYTES
            && sync.bus_addr().is_aligned(line)
            && sync_va.is_multiple_of(line)
            && sync_va >> 48 == 0;
        if !good {
            return Err((Invalid::Queue.into(), ring, sync));
        }
        sync.zero(0, J * SYNC_BYTES);
        sync.sync_for_device(0, J * SYNC_BYTES);
        let ring =
            WordRing::new(ring, size / 8, 0x1000).unwrap_or_else(|_| unreachable!("checked above"));
        Ok(Self {
            ring,
            sync,
            sync_va,
            line: Timeline::new(id, 0),
            records: [Record::default(); J],
            told: 0,
            past: 0,
            behind: false,
            since: None,
            ask_at: Instant::ZERO,
            registers: registers as u8,
            scoreboards: scoreboards as u8,
        })
    }

    /// The job numbers.
    #[must_use]
    pub const fn timeline(&self) -> &Timeline<u64> {
        &self.line
    }

    /// Put a job in the ring and move `INSERT`: for a queue whose group is
    /// not attached yet. [`Controller::submit`] does this and more. The
    /// commands and all they use must have reached memory before `flush_id`
    /// was read, 0 always flushes.
    pub fn push<B: Barrier>(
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
        let slot = ((self.line.issued() + 1) % J as u64) as usize;
        let at = slot * SYNC_BYTES;
        let job = Job {
            stream: stream.va,
            len: stream.len,
            flush_id,
            sync: self.sync_va + at as u64,
        };
        let signalled = self.ring.tail() + u64::from(JOB_SIGNALLED);
        let Some(mut batch) = self.ring.batch(JOB_WORDS) else {
            return Err(Invalid::RingFull.into());
        };
        batch.extend(job.encode(self.registers, self.scoreboards));
        batch.pad_to(PER_LINE, NOP);
        let end = batch.commit().ok_or(Invalid::RingFull)?;
        let point = self.line.issue().ok_or(Invalid::RingFull)?;
        self.records[slot] = Record {
            signalled,
            end,
            failed: false,
        };
        // Its last user has been reported, so the GPU is done with it.
        self.sync.zero(at, 16);
        self.sync.sync_for_device(at, 16);
        // INSERT counts bytes and never wraps.
        self.ring.publish(b, |tail| queue.publish(b, tail * 8));
        Ok(point)
    }

    /// Look how far the queue has got. True if a job ended.
    pub(crate) fn poll<B: Barrier>(&mut self, b: &B, queue: &Queue<D>) -> bool {
        let read = queue.extract() / 8;
        self.behind = false;
        let mut upto = self.line.done();
        while upto < self.line.issued() {
            let slot = ((upto + 1) % J as u64) as usize;
            let at = slot * SYNC_BYTES;
            self.sync.sync_for_cpu(at, 16);
            if self.sync.read_u64_le(at) == 0 {
                break;
            }
            let r = &mut self.records[slot];
            if r.signalled > read {
                self.behind = true;
                break;
            }
            b.fence(Fence::DmaRead);
            r.failed = self.sync.read_u32_le(at + STATUS) != 0;
            self.past = r.end;
            upto += 1;
        }
        // What has been read can be written again. The words after the
        // addition may still be waiting for that.
        let _released = self.ring.release(read.min(self.past));
        if !self.behind || upto != self.line.done() {
            self.since = None;
        }
        matches!(self.line.observe(upto), Observed::Advanced(_))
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
            return Err(Invalid::GroupOver.into());
        }
        b.fence(Fence::DmaWrite);
        let flush_id = self.latest_flush();
        let point = jobs.push(b, groups.queue_mut(group, queue)?, stream, flush_id)?;
        let tick = self.kick(b, groups, group, queue)?;
        Ok((point, tick))
    }

    /// Look which jobs have ended. This is a cheap look at memory that never
    /// waits and works in every state of the GPU. Call it for every
    /// queue with jobs in flight when [`Seen::sync`](crate::sched::Seen::sync)
    /// is set, and for a group that was
    /// [reported](crate::sched::Report::Ended) over or was detached: all it
    /// had left has then failed. A job that matters also has a deadline,
    /// because its stream may never end.
    ///
    /// linux: `queue_check_job_completion()`
    pub fn poll_jobs<B: Barrier + Clock, const G: usize, const J: usize>(
        &mut self,
        b: &B,
        groups: &Groups<D, Q, G>,
        group: Handle,
        queue: usize,
        jobs: &mut Jobs<D, J>,
    ) -> Result<Progress> {
        let g = groups.get(group).ok_or(Invalid::Handle)?;
        jobs.poll(b, g.queue(queue).ok_or(Invalid::Queue)?);
        let mut tick = false;
        if g.phase() == Phase::Over {
            jobs.abandon();
        } else if jobs.behind
            && let Some(page) = g.doorbell()
            && self.running().is_ok()
        {
            // At once, then after as long again as it has taken so far. A
            // stream that signals for a job it has not finished gains nothing
            // but a tick now and then. In between, other news make the caller
            // look, and ringing each time could keep the answer from coming.
            let now = b.now();
            let since = *jobs.since.get_or_insert_with(|| {
                jobs.ask_at = now;
                now
            });
            if now >= jobs.ask_at {
                self.fw.ring_page(b, page);
                let wait = now.since(since).min(self.gpu.config().period);
                jobs.ask_at = now.saturating_add(wait);
            }
            self.sched.look_again(jobs.ask_at);
            tick = true;
        }
        Ok(Progress {
            done: jobs.told != jobs.line.done(),
            tick,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use hw::NopHal;
    use hw::dma::HostDma;
    use std::vec::Vec;

    type Mem = HostDma<Vec<u8>>;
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
            dma(J * SYNC_BYTES, 0x20_0000),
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
    /// The GPU adds 1 to the object of job `n`.
    fn finish<const J: usize>(j: &mut Jobs<Mem, J>, n: u64, status: u32) {
        let at = (n % J as u64) as usize * SYNC_BYTES;
        let old = j.sync.read_u64_le(at);
        j.sync.write_u64_le(at, old + 1);
        j.sync.write_u32_le(at + STATUS, status);
    }
    fn told<const J: usize>(j: &mut Jobs<Mem, J>) -> Vec<(u64, bool)> {
        core::iter::from_fn(|| j.next_done())
            .map(|d| (d.point.seqno, d.failed))
            .collect()
    }

    #[test]
    fn done_needs_both_witnesses() {
        let (mut j, mut q) = parts::<8>();
        let hal = NopHal::new();
        for n in 1..=3 {
            assert_eq!(push(&mut j, &mut q), n);
        }
        assert_eq!(q.insert(), 3 * JOB);
        assert!(!j.poll(&hal, &q));
        // A stream writes the objects itself: nothing has been read yet.
        for n in 1..=3 {
            finish(&mut j, n, 0);
        }
        assert!(!j.poll(&hal, &q));
        assert_eq!(told(&mut j), []);
        q.read_up_to(2 * JOB);
        assert!(j.poll(&hal, &q));
        assert_eq!(told(&mut j), [(1, false), (2, false)]);
        q.read_up_to(3 * JOB);
        assert!(j.poll(&hal, &q));
        assert!(!j.poll(&hal, &q));
        assert_eq!(told(&mut j), [(3, false)]);
        // Read, but not finished.
        push(&mut j, &mut q);
        q.read_up_to(4 * JOB);
        assert!(!j.poll(&hal, &q));
    }

    /// The interrupt comes from the addition. The error barrier and the
    /// padding behind it may be read much later, and their room is not free
    /// before.
    #[test]
    fn a_job_is_over_when_its_addition_was_read() {
        let (mut j, mut q) = parts::<8>();
        let hal = NopHal::new();
        push(&mut j, &mut q);
        finish(&mut j, 1, 0);
        q.read_up_to(9 * 8);
        assert!(!j.poll(&hal, &q) && j.behind);
        q.read_up_to(10 * 8);
        assert!(j.poll(&hal, &q) && !j.behind);
        assert_eq!(told(&mut j), [(1, false)]);
        assert_eq!(j.ring.head(), 10);
        q.read_up_to(JOB);
        assert!(!j.poll(&hal, &q));
        assert_eq!(j.ring.head(), 16);
    }

    /// However many jobs end between two looks.
    #[test]
    fn an_error_belongs_to_its_own_job() {
        let (mut j, mut q) = parts::<8>();
        for n in 1..=5 {
            push(&mut j, &mut q);
            finish(&mut j, n, u32::from(n == 2 || n == 4));
        }
        q.read_up_to(5 * JOB);
        assert!(j.poll(&NopHal::new(), &q));
        let want = [(1, false), (2, true), (3, false), (4, true), (5, false)];
        assert_eq!(told(&mut j), want);
    }

    /// What its last user left behind says nothing about the next job.
    #[test]
    fn a_used_object_does_not_count() {
        let (mut j, mut q) = parts::<1>();
        let hal = NopHal::new();
        push(&mut j, &mut q);
        finish(&mut j, 1, 7);
        q.read_up_to(2 * JOB);
        assert!(j.poll(&hal, &q));
        assert_eq!(told(&mut j), [(1, true)]);
        push(&mut j, &mut q);
        assert!(!j.poll(&hal, &q));
        finish(&mut j, 2, 0);
        assert!(j.poll(&hal, &q));
        assert_eq!(told(&mut j), [(2, false)]);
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
        assert!(j.poll(&hal, &q));
        // Room is made by telling, so that no record is overwritten.
        assert_eq!(j.push(&hal, &mut q, STREAM, 0), full);
        assert_eq!(told(&mut j), [(1, false)]);
        push(&mut j, &mut q);
        j.abandon();
        assert_eq!(told(&mut j), [(2, true), (3, true)]);
        assert!(!j.poll(&hal, &q));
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
            assert!(j.poll(&hal, &q));
            assert_eq!(told(&mut j), [(n, false)]);
            assert_eq!(push(&mut j, &mut q), n + 31);
            assert_eq!(q.insert(), (n + 31) * JOB);
        }
    }

    #[test]
    fn unsuitable_parts_come_back() {
        let make = |ring: usize, size, sync: (usize, u64), va, f| {
            let sync = dma(sync.0, sync.1);
            Jobs::<_, 4>::new(dma(ring, 0x10_0000), size, sync, va, 0, f).is_ok()
        };
        let f = features(96, 8);
        assert!(make(4096, 4096, (512, 0x2000), 0x1000, f));
        assert!(!make(4096, 4096, (511, 0x2000), 0x1000, f));
        assert!(!make(4096, 8192, (512, 0x2000), 0x1000, f));
        assert!(!make(8192, 6144, (512, 0x2000), 0x1000, f));
        assert!(!make(4096, 4096, (512, 0x2040), 0x1000, f));
        assert!(!make(4096, 4096, (512, 0x2000), 0x1040, f));
        assert!(!make(4096, 4096, (512, 0x2000), 0x1000, features(2, 8)));
        assert!(!make(4096, 4096, (512, 0x2000), 0x1000, features(96, 0)));
    }
}
