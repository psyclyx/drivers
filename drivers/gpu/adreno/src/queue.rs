//! The ring: submissions in order, completion that a user stream cannot
//! forge, and replay after a reset.
//!
//! # When a submission is done
//!
//! Two words in memory say so, and both must.
//!
//! * The **fence** gets the submission's number after a cache flush. Packet
//!   writes are unprivileged on this chip, so the page is writable by user
//!   streams, and its value is only a claim.
//! * The **shadow** of the ring's read pointer is in a privileged page.
//!   Only the microcode writes there. It gets past a submission's
//!   `CP_WHERE_AM_I` after the flush, so it proves the submission ended.
//!
//! The interrupt comes from a second write of the fence *after* the shadow.
//! In Linux's order the interrupt comes first; a host that looks at once and
//! wants to see both would then miss the completion with nothing left to
//! wake it.
//!
//! # After a reset
//!
//! [`settle`](Queue::settle) sorts the outstanding submissions into
//! finished, guilty and never started, and [`replay`](Queue::replay) emits
//! the last group again under the same numbers, so a [`Point`] someone
//! waits for keeps its meaning.
use crate::chip::Chip;
use crate::pm4;
use crate::regs::{CORE_LEN, CP_RB_WPTR, CP_SCRATCH_REG};
use crate::space::{Globals, PAGE, Part, Table};
use crate::sqe::Microcode;
use crate::{Invalid, Result};
use gpu::{Cause, Counter, Fault, Point, Scope, Timeline};
use hw::ring::WordRing;
use hw::{Barrier, DmaBuffer, Fence, Mmio};
use iommu::prot::Prot;

/// Words in the ring.
pub const RING_WORDS: u32 = 8192;
const RING_BYTES: usize = RING_WORDS as usize * 4;
/// `CP_RB_CNTL`: 2^12 quadwords, read pointer blocks of 2^2 quadwords, and
/// no read pointer writes by the hardware, which would be unprivileged.
pub(crate) const RB_CNTL: u32 = 0x0800_020c;

const SHADOW: u64 = 0x8000;
const FENCE: u64 = 0x9000;
/// The word `first_fence` uses, apart from the submissions' own.
const PROBE: usize = 0x40;
const UCODE: u64 = 0x1_0000;
const UCODE_MAX: usize = (Globals::SPAN - UCODE) as usize;

const READ_ONLY: Prot = Prot::READ;
const KERNEL_RW: Prot = Prot::RW.with(Prot::NOEXEC).with(Prot::PRIV);
const USER_RW: Prot = Prot::RW.with(Prot::NOEXEC);

/// The memory a queue lives in. Page aligned, whole pages, all of it
/// readable by every address space, so give it pages of its own.
#[derive(Debug)]
pub struct Pages<D> {
    /// [`RING_WORDS`] words.
    pub ring: D,
    /// One page. The only one the kernel's rights guard.
    pub shadow: D,
    /// One page.
    pub fence: D,
    /// The microcode, rounded up to pages.
    pub microcode: D,
}

/// User commands: `dwords` words at `va` in the submission's space.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stream {
    /// Address, word aligned.
    pub va: u64,
    /// Length in words.
    pub dwords: u32,
}

/// How a submission ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// It ran.
    Done,
    /// It ran, at least in part, and failed.
    Failed(Fault),
    /// It never ran: its space was gone when it was to be replayed.
    Dropped,
}

/// A finished submission.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Which.
    pub point: Point,
    /// How it ended.
    pub outcome: Outcome,
}

/// The write pointer register, for the one context that submits.
#[derive(Debug, Clone)]
pub struct Doorbell<M>(pub(crate) M);

impl<M: Mmio> Doorbell<M> {
    #[inline(always)]
    fn ring(&self, index: u32) {
        self.0.write(CP_RB_WPTR, index);
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stage {
    /// Waiting for `replay`.
    Queued,
    /// In the ring. Witnessed once the ring's head reaches `end`.
    Emitted {
        end: u64,
    },
    Settled(Outcome),
}

#[derive(Debug, Clone, Copy)]
struct Record<const S: usize> {
    seqno: u64,
    table: Table,
    streams: [Stream; S],
    count: u8,
    stage: Stage,
}

/// The ring and up to `N` submissions of up to `S` streams each.
#[derive(Debug)]
pub struct Queue<D, const N: usize, const S: usize = 4> {
    chip: &'static Chip,
    base: u64,
    ring: WordRing<D, u32>,
    shadow: D,
    fence: D,
    microcode: D,
    microcode_len: u64,
    timeline: Timeline<u32>,
    /// The highest number the fence page has claimed so far.
    claimed: u64,
    records: [Option<Record<S>>; N],
    /// Index of the oldest record.
    first: usize,
    /// Outstanding records.
    len: usize,
    /// The kernel's table.
    kernel: Table,
    /// The table after everything in the ring has run.
    current: Table,
    /// The table after everything *known* to have run.
    resident: Table,
    /// The controller has the ring running.
    pub(crate) live: bool,
}

const NOWHERE: Table = Table { ttbr0: 0, tag: 0 };

/// Words one submission takes at most.
#[must_use]
pub const fn words(streams: usize) -> usize {
    20 + 4 + 4 * streams + 2 + 6 + 1 + 3 + 6
}

impl<D: DmaBuffer, const N: usize, const S: usize> Queue<D, N, S> {
    /// `N` submissions always fit in the ring, so only `N` limits them.
    const FITS: () = assert!(
        N > 0 && S > 0 && S < 256 && N * words(S) + 64 < RING_WORDS as usize,
        "too many submissions of too many streams for the ring"
    );

    /// Lay the queue out in `pages` with the globals at `base` in every
    /// space, and load the microcode. `timeline` names its points.
    ///
    /// The numbers start just short of where 32 bits wrap, so that the wrap
    /// is exercised within a day and not after a year.
    pub fn new(
        chip: &'static Chip,
        pages: Pages<D>,
        microcode: &Microcode<'_>,
        base: u64,
        timeline: u32,
    ) -> core::result::Result<Self, (crate::Error, Pages<D>)> {
        const { Self::FITS };
        let body = microcode.body();
        let code_len = body.len().next_multiple_of(PAGE);
        let fits = |buf: &D, need: usize| {
            if buf.len() < need || !buf.bus_addr().is_aligned(PAGE as u64) {
                return Err(Invalid::Buffer {
                    need,
                    have: buf.len(),
                });
            }
            Ok(())
        };
        let check = || {
            fits(&pages.ring, RING_BYTES)?;
            fits(&pages.shadow, PAGE)?;
            fits(&pages.fence, PAGE)?;
            fits(&pages.microcode, code_len)?;
            if code_len > UCODE_MAX {
                return Err(Invalid::Image);
            }
            if !Globals::fits(chip, base) {
                return Err(Invalid::Globals { base });
            }
            Ok(())
        };
        if let Err(e) = check() {
            return Err((e.into(), pages));
        }
        let Pages {
            mut ring,
            mut shadow,
            mut fence,
            microcode: mut code,
        } = pages;
        // User streams can read these pages, so nothing old may stay.
        for (buf, len) in [
            (&mut ring, RING_BYTES),
            (&mut shadow, PAGE),
            (&mut fence, PAGE),
            (&mut code, code_len),
        ] {
            buf.zero(0, len);
        }
        code.write_bytes(0, body);
        for (buf, len) in [
            (&ring, RING_BYTES),
            (&shadow, PAGE),
            (&fence, PAGE),
            (&code, code_len),
        ] {
            buf.sync_for_device(0, len);
        }
        let start = u64::from(u32::MAX - 0xfff);
        Ok(Self {
            chip,
            base,
            ring: WordRing::new(ring, RING_WORDS, PAGE as u64).expect("size and alignment checked"),
            shadow,
            fence,
            microcode: code,
            microcode_len: code_len as u64,
            timeline: Timeline::new(timeline, start),
            claimed: start,
            records: [None; N],
            first: 0,
            len: 0,
            kernel: NOWHERE,
            current: NOWHERE,
            resident: NOWHERE,
            live: false,
        })
    }

    /// What every [`Space`](crate::Space) has to map.
    #[must_use]
    pub fn globals(&self) -> Globals {
        let part = |offset, pa: hw::BusAddr, len, prot| Part {
            offset,
            pa: pa.0,
            len,
            prot,
        };
        Globals {
            chip: self.chip,
            base: self.base,
            parts: [
                part(
                    0,
                    self.ring.bus_addr(),
                    RING_BYTES as u64,
                    READ_ONLY.with(Prot::NOEXEC),
                ),
                part(SHADOW, self.shadow.bus_addr(), PAGE as u64, KERNEL_RW),
                part(FENCE, self.fence.bus_addr(), PAGE as u64, USER_RW),
                // The only one the microcode engine may execute.
                part(
                    UCODE,
                    self.microcode.bus_addr(),
                    self.microcode_len,
                    READ_ONLY,
                ),
            ],
        }
    }

    /// Give the memory back. The GPU must be powered down.
    #[must_use]
    pub fn into_buffers(self) -> Pages<D> {
        Pages {
            ring: self.ring.into_buffer(),
            shadow: self.shadow,
            fence: self.fence,
            microcode: self.microcode,
        }
    }

    pub(crate) const fn ring_va(&self) -> u64 {
        self.base
    }
    pub(crate) const fn shadow_va(&self) -> u64 {
        self.base + SHADOW
    }
    pub(crate) const fn microcode_va(&self) -> u64 {
        self.base + UCODE
    }

    // ---- submission ------------------------------------------------------

    fn record(&self, i: usize) -> &Record<S> {
        self.records[(self.first + i) % N]
            .as_ref()
            .expect("an outstanding record")
    }
    fn record_mut(&mut self, i: usize) -> &mut Record<S> {
        self.records[(self.first + i) % N]
            .as_mut()
            .expect("an outstanding record")
    }

    /// Submissions not yet returned by [`poll`](Self::poll).
    #[must_use]
    pub const fn outstanding(&self) -> usize {
        self.len
    }

    /// Run `streams` in order in `table`'s space. With no streams this only
    /// moves the GPU there and signals.
    ///
    /// The memory of the streams, and all they use, must stay mapped until
    /// the point is done.
    #[inline]
    pub fn submit<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bell: &Doorbell<M>,
        table: Table,
        streams: &[Stream],
    ) -> Result<Point> {
        if !self.live {
            return Err(Invalid::Asleep.into());
        }
        if streams.len() > S {
            return Err(Invalid::Streams {
                have: streams.len(),
                max: S,
            }
            .into());
        }
        for s in streams {
            let bytes = u64::from(s.dwords) * 4;
            let fits = s.va.is_multiple_of(4)
                && s.va
                    .checked_add(bytes)
                    .is_some_and(|end| end <= 1 << self.chip.va_bits);
            if s.dwords == 0 || s.dwords > pm4::IB_SIZE_MASK || !fits {
                return Err(Invalid::Stream { va: s.va }.into());
            }
        }
        if (0..self.len).any(|i| self.record(i).stage == Stage::Queued) {
            return Err(Invalid::Replay.into());
        }
        if self.len == N {
            return Err(Invalid::Full.into());
        }
        // Two tables under one ASID would read each other's translations.
        let clash = |t: Table| t.asid() == table.asid() && t.ttbr0 != table.ttbr0;
        if clash(self.kernel) || clash(self.resident) || self.uses(clash) {
            return Err(Invalid::Asid(table.asid()).into());
        }
        let point = self.timeline.issue().ok_or(Invalid::Full)?;
        let mut kept = [Stream { va: 0, dwords: 0 }; S];
        kept[..streams.len()].copy_from_slice(streams);
        self.records[(self.first + self.len) % N] = Some(Record {
            seqno: point.seqno,
            table,
            streams: kept,
            count: streams.len() as u8,
            stage: Stage::Queued,
        });
        self.len += 1;
        self.emit(self.len - 1);
        self.publish(b, bell);
        Ok(point)
    }

    fn uses(&self, test: impl Fn(Table) -> bool) -> bool {
        (0..self.len).any(|i| {
            let r = self.record(i);
            !matches!(r.stage, Stage::Settled(_)) && test(r.table)
        })
    }

    /// Put record `i` in the ring.
    #[inline]
    fn emit(&mut self, i: usize) {
        let r = *self.record(i);
        let (fence, shadow) = (self.base + FENCE, self.shadow_va());
        let switch = r.table != self.current;
        let seqno = <u32 as Counter>::truncate(r.seqno);
        let mut w = self
            .ring
            .batch(words(S) as u32)
            .expect("N submissions fit in the ring");
        if switch {
            w.extend(pm4::switch_table(r.table.ttbr0, r.table.tag));
        }
        w.extend(pm4::event(pm4::PC_CCU_INVALIDATE_DEPTH));
        w.extend(pm4::event(pm4::PC_CCU_INVALIDATE_COLOR));
        for s in &r.streams[..usize::from(r.count)] {
            w.extend(pm4::indirect_buffer(s.va, s.dwords));
        }
        // For a reader of the registers after a hang.
        w.extend(pm4::write(CP_SCRATCH_REG.at(2, 4), seqno));
        w.extend(pm4::fence(fence, seqno, false));
        w.extend(pm4::wait_for_idle());
        w.extend(pm4::where_am_i(shadow));
        let end = w.position();
        w.extend(pm4::fence(fence, seqno, true));
        w.commit().expect("no more words than asked for");
        self.record_mut(i).stage = Stage::Emitted { end };
        self.current = r.table;
    }

    fn publish<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, bell: &Doorbell<M>) {
        self.ring
            .publish(b, |tail| bell.ring((tail % u64::from(RING_WORDS)) as u32));
    }

    // ---- completion ------------------------------------------------------

    /// Look at the two witnesses.
    #[inline]
    fn observe<B: Barrier + ?Sized>(&mut self, b: &B) {
        self.shadow.sync_for_cpu(0, 4);
        self.fence.sync_for_cpu(0, 4);
        let index = self.shadow.read_u32_le(0);
        let raw = self.fence.read_u32_le(0);
        b.fence(Fence::DmaRead);
        // An index that was never published is left alone.
        let _behind = self.ring.release_index(index);
        let ahead = <u32 as Counter>::ahead(raw, self.claimed);
        if ahead <= self.timeline.issued() - self.claimed {
            self.claimed += ahead;
        }
        // The space of the last submission that ended.
        for i in 0..self.len {
            if self.passed(i) {
                self.resident = self.record(i).table;
            }
        }
    }

    /// Has the shadow passed record `i`?
    fn passed(&self, i: usize) -> bool {
        matches!(self.record(i).stage, Stage::Emitted { end } if end <= self.ring.head())
    }

    /// Do both witnesses say that record `i` has ended?
    fn finished(&self, i: usize) -> bool {
        self.live && self.passed(i) && self.record(i).seqno <= self.claimed
    }

    /// The oldest submission, if it has finished. Call until `None`. After
    /// that everything a finished submission wrote may be read.
    ///
    /// Data that a stream left in the colour or depth cache is not written
    /// yet. See the README.
    #[inline]
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Completion> {
        if self.len == 0 {
            return None;
        }
        if self.live {
            self.observe(b);
        }
        let r = *self.record(0);
        let outcome = match r.stage {
            Stage::Settled(outcome) => outcome,
            Stage::Emitted { .. } if self.finished(0) => Outcome::Done,
            _ => return None,
        };
        self.records[self.first] = None;
        self.first = (self.first + 1) % N;
        self.len -= 1;
        self.timeline.observe(<u32 as Counter>::truncate(r.seqno));
        Some(Completion {
            point: Point {
                timeline: self.timeline.id(),
                seqno: r.seqno,
            },
            outcome,
        })
    }

    /// Has [`poll`](Self::poll) returned this point? `None` for a point of
    /// another queue.
    #[must_use]
    pub const fn is_done(&self, point: Point) -> Option<bool> {
        self.timeline.is_done(point)
    }

    /// The number of the submission the GPU is on, for the
    /// [`Watchdog`](crate::Watchdog). Looks at memory, so work that ended
    /// without anyone being told is not named: [`poll`](Self::poll) has it.
    /// Neither is one that [`settle`](Self::settle) has decided on.
    #[must_use]
    pub fn running<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<u64> {
        if !self.live || self.len == 0 {
            return None;
        }
        self.observe(b);
        let emitted = |i: &usize| matches!(self.record(*i).stage, Stage::Emitted { .. });
        // One whose fence is missing though the shadow passed it (a stream
        // can spoil the page) comes second. It must not be forgotten, or
        // nothing would ever wake the host for it.
        (0..self.len)
            .find(|i| emitted(i) && !self.passed(*i))
            .or_else(|| (0..self.len).find(|i| emitted(i) && !self.finished(*i)))
            .map(|i| self.record(i).seqno)
    }

    /// May the GPU walk this table, now or later?
    ///
    /// The space that ran last counts until the *end* of a submission in
    /// another one has been seen: the switch itself is only a ring entry.
    #[must_use]
    pub fn holds(&self, table: Table) -> bool {
        let same = |t: Table| t.ttbr0 == table.ttbr0;
        same(self.resident) || same(self.kernel) || same(self.current) || self.uses(same)
    }

    // ---- recovery --------------------------------------------------------

    /// Decide what becomes of everything outstanding. The GPU must have
    /// been halted or have lost its power.
    ///
    /// Submissions that the privileged shadow has passed are done, whatever
    /// the fence page says by now. The next one was running and fails. The
    /// rest never started and wait for [`replay`](Self::replay). They keep
    /// their numbers.
    ///
    /// Give `ttbr0` only for a page fault that
    /// [stalled](crate::SmmuFault::is_stalled): that names the space. If it
    /// is not the space of the submission that was running, that one fails as
    /// collateral. Otherwise its cause is `fault`.
    ///
    /// Calling it again changes nothing.
    pub fn settle<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        fault: Fault,
        ttbr0: Option<u64>,
    ) -> Result<()> {
        if self.live {
            return Err(Invalid::State.into());
        }
        if !(0..self.len).any(|i| matches!(self.record(i).stage, Stage::Emitted { .. })) {
            return Ok(());
        }
        self.observe(b);
        let mut guilty = true;
        for i in 0..self.len {
            let passed = self.passed(i);
            let r = self.record_mut(i);
            if !matches!(r.stage, Stage::Emitted { .. }) {
                continue;
            }
            r.stage = if passed {
                Stage::Settled(Outcome::Done)
            } else if core::mem::take(&mut guilty) {
                let fault = match ttbr0 {
                    Some(t) if t != r.table.ttbr0 => Fault {
                        cause: Cause::Collateral,
                        scope: Scope::Work,
                        code: fault.code,
                    },
                    _ => fault,
                };
                Stage::Settled(Outcome::Failed(fault))
            } else {
                Stage::Queued
            };
        }
        Ok(())
    }

    /// Emit what [`settle`](Self::settle) left over, in the old order. A
    /// submission that `keep` refuses is dropped; refuse those whose space
    /// is gone.
    pub fn replay<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bell: &Doorbell<M>,
        mut keep: impl FnMut(Point, Table) -> bool,
    ) -> Result<()> {
        if !self.live {
            return Err(Invalid::Asleep.into());
        }
        let id = self.timeline.id();
        for i in 0..self.len {
            let r = *self.record(i);
            if r.stage != Stage::Queued {
                continue;
            }
            let point = Point {
                timeline: id,
                seqno: r.seqno,
            };
            if keep(point, r.table) {
                self.emit(i);
            } else {
                self.record_mut(i).stage = Stage::Settled(Outcome::Dropped);
            }
        }
        self.publish(b, bell);
        Ok(())
    }

    // ---- for the controller ----------------------------------------------

    /// Start over at ring index 0, in the kernel's table, as the GPU does
    /// after power-up. Refused while submissions are in the ring.
    pub(crate) fn restart(&mut self, kernel: Table) -> Result<()> {
        if (0..self.len).any(|i| matches!(self.record(i).stage, Stage::Emitted { .. })) {
            return Err(Invalid::Busy.into());
        }
        self.ring.reset();
        // The shadow says 0 before the GPU has run anything. The fence
        // page holds whatever a user stream left.
        self.shadow.write_u32_le(0, 0);
        self.shadow.sync_for_device(0, 4);
        self.fence
            .write_u32_le(0, <u32 as Counter>::truncate(self.timeline.done()));
        self.fence.write_u32_le(PROBE, 0);
        self.fence.sync_for_device(0, PAGE);
        self.claimed = self.timeline.done();
        (self.kernel, self.current, self.resident) = (kernel, kernel, kernel);
        Ok(())
    }

    /// The power has gone, and with it every reference to a table.
    pub(crate) fn unplug(&mut self) {
        self.live = false;
        (self.kernel, self.current, self.resident) = (NOWHERE, NOWHERE, NOWHERE);
    }

    /// Kernel packets, then the shadow. Not a submission.
    pub(crate) fn command<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bell: &Doorbell<M>,
        packets: impl IntoIterator<Item = u32>,
    ) {
        let shadow = self.shadow_va();
        let mut w = self.ring.batch(32).expect("the ring was just reset");
        w.extend(packets);
        w.extend(pm4::where_am_i(shadow));
        w.commit().expect("kernel packets are short");
        self.publish(b, bell);
    }

    /// Has the GPU consumed the whole ring? Only true to say while the last
    /// thing in it came from [`command`](Self::command).
    pub(crate) fn drained<B: Barrier + ?Sized>(&mut self, b: &B) -> bool {
        self.observe(b);
        self.ring.head() == self.ring.published()
    }

    pub(crate) const fn probe_va(&self) -> u64 {
        self.base + FENCE + PROBE as u64
    }
    pub(crate) fn probe(&self) -> u32 {
        self.fence.sync_for_cpu(PROBE, 4);
        self.fence.read_u32_le(PROBE)
    }
}

const _: () = assert!(CORE_LEN > CP_RB_WPTR.offset);

#[cfg(test)]
mod tests;
