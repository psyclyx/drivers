//! The ring: submissions in order, completion from memory, and replay after
//! a reset.
//!
//! # When a submission is done
//!
//! The last thing a submission does is clean the caches and store its number
//! in a page that only the kernel's packets can write: this generation
//! writes ring packets with privilege and stream packets without
//! (`CP_APRIV_CNTL`). So one word is the witness, and no stream can forge
//! it. The interrupt is raised by the same event, after the store.
//!
//! BV runs ahead of BR. BV cleans and stores first, and BR waits for that
//! before it stores the number that counts.
//!
//! # After a reset
//!
//! Each thread also stores the number of a submission when it *starts* on
//! it. So [`settle`](Queue::settle) knows which one was running, and
//! [`replay`](Queue::replay) emits those behind it again under the same
//! numbers. A [`Point`] someone waits for keeps its meaning.
//!
//! Within one address space BV may already be in the submission after the
//! one BR is in. Then the older one is blamed, whichever thread failed, and
//! the visibility half of the younger one runs a second time. A change of
//! space keeps the threads together, so this never crosses into another.
//!
//! # The write pointer may be refused
//!
//! The GMU collapses the core between frames. A write that arrives then is
//! dropped, wakes the core, and has to be made again. [`Queue::submit`]
//! writes once and says whether it went through; [`Queue::flush`] waits and
//! repeats.
use crate::chip::{Chip, Pipe};
use crate::pm4::{self, BOTH, BR, BV};
use crate::regs::{self, FenceStatus};
use crate::sqe::Microcode;
use crate::{Error, Invalid, Result, Wait};
use gpu::{Cause, Counter, Fault, Point, Scope, Timeline};
use hw::ring::WordRing;
use hw::{Barrier, Bound, BusAddr, Diag, DmaBuffer, Fence, Mmio, Sleep, wait};
use iommu::prot::Prot;

/// Bytes per page.
pub const PAGE: usize = 4096;
/// Words in the ring.
pub const RING_WORDS: u32 = 8192;
pub(crate) const RING_BYTES: usize = RING_WORDS as usize * 4;
/// `CP_RB_CNTL` (`GEN8_CP_RB_CNTL_DEFAULT`): 2^12 quadwords, and the read
/// pointer stored every 2^2 quadwords.
pub(crate) const RB_CNTL: u32 = 0x20c;

/// Bytes the globals take, whatever the microcode needs.
pub const SPAN: u64 = 0x4_0000;
const SHARED: u64 = 0x8000;
const RESTORE: u64 = 0x9000;
const UCODE: u64 = 0x1_0000;
const UCODE_MAX: usize = (SPAN - UCODE) as usize;

/// Words of the shared page, each on a cache line of its own.
const FENCE: usize = 0x00;
const FENCE_BV: usize = 0x40;
const STARTED: usize = 0x80;
/// BV starts a submission before BR does, so it has a word of its own.
const STARTED_BV: usize = 0x180;
const READ_BR: usize = 0xc0;
const READ_BV: usize = 0x100;
/// The word `first_fence` uses, apart from the submissions' own.
const PROBE: usize = 0x140;
/// The table the ring is in, for the one that changes rings: `TTBR0`, tag.
const TABLE: usize = 0x1c0;

/// The memory a queue lives in. Page aligned, whole pages.
#[derive(Debug)]
pub struct Pages<D> {
    /// [`RING_WORDS`] words.
    pub ring: D,
    /// One page: fences and read pointers.
    pub shared: D,
    /// One page: registers the microcode restores.
    pub restore: D,
    /// The microcode, rounded up to pages.
    pub microcode: D,
}

/// One buffer of the kernel's that every address space maps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Global {
    /// Its address in every space.
    pub va: u64,
    /// Where it is.
    pub pa: BusAddr,
    /// Bytes.
    pub len: u64,
    /// Who may do what there. All of it is privileged.
    pub prot: Prot,
}

/// An address space as the ring names it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Table {
    /// Root table and ASID, as `TTBR0` wants them. The microcode empties the
    /// TLB when it changes, so spaces may share an ASID, as Linux's do.
    pub ttbr0: u64,
    /// The caller's name for the space, which the SMMU reports with a fault.
    pub tag: u32,
}

const NOWHERE: Table = Table { ttbr0: 0, tag: 0 };

/// User commands: `dwords` words at `va` in the submission's space.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stream {
    /// Address, word aligned.
    pub va: u64,
    /// Length in words.
    pub dwords: u32,
}

impl Stream {
    /// Can it be a stream at all?
    #[inline]
    pub(crate) fn check(&self, chip: &Chip) -> Result<()> {
        let end = self.va.checked_add(u64::from(self.dwords) * 4);
        let fits = self.va.is_multiple_of(4) && end.is_some_and(|e| e <= 1 << chip.va_bits);
        if self.dwords == 0 || self.dwords > pm4::IB_SIZE_MASK || !fits {
            return Err(Invalid::Stream { va: self.va }.into());
        }
        Ok(())
    }
}

/// On-chip memory hides whatever is mapped there.
pub(crate) fn check_globals(
    chip: &Chip,
    base: u64,
    span: u64,
) -> core::result::Result<(), Invalid> {
    let end = base.checked_add(span);
    let hidden = chip.gmem_base + u64::from(chip.gmem);
    if !base.is_multiple_of(PAGE as u64)
        || end.is_none_or(|end| base < hidden && end > chip.gmem_base)
    {
        return Err(Invalid::Globals { base });
    }
    Ok(())
}

/// A submission in the ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "if it was not delivered, flush has to repeat the write"]
pub struct Submitted {
    /// Done when it is.
    pub point: Point,
    /// The core has seen the write pointer. If not it is waking up, and
    /// [`Queue::flush`] has to follow.
    pub delivered: bool,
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
pub struct Doorbell<M> {
    pub(crate) core: M,
    pub(crate) gmu: M,
    pub(crate) bound: Bound,
}

impl<M: Mmio> Doorbell<M> {
    /// Write, and see whether the GMU let it through
    /// (`gen8_fenced_write()`).
    #[inline(always)]
    fn ring(&self, index: u32) -> Result<bool> {
        self.core.write(regs::CP_RB_WPTR_GC, index);
        let status = self.gmu.read(regs::GMUAO_AHB_FENCE_STATUS);
        if status.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(!status.is_set(FenceStatus::WRITE_DROPPED_0))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stage {
    /// Waiting for `replay`.
    Queued,
    /// In the ring up to there.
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

/// What only one ring needs, however many there are.
#[derive(Debug)]
pub(crate) struct Code<D> {
    restore: D,
    microcode: D,
    len: u64,
}

pub(crate) fn check_buffer<D: DmaBuffer>(
    buf: &D,
    need: usize,
) -> core::result::Result<(), Invalid> {
    let have = buf.len();
    if have < need || !buf.bus_addr().is_aligned(PAGE as u64) {
        return Err(Invalid::Buffer { need, have });
    }
    Ok(())
}

impl<D: DmaBuffer> Code<D> {
    fn check(restore: &D, microcode: &D, image: &Microcode<'_>) -> Result<()> {
        let len = image.body().len().next_multiple_of(PAGE);
        check_buffer(restore, PAGE)?;
        check_buffer(microcode, len)?;
        if len > UCODE_MAX {
            return Err(Invalid::Image.into());
        }
        Ok(())
    }
    pub(crate) fn new(mut restore: D, mut microcode: D, image: &Microcode<'_>) -> Result<Self> {
        Self::check(&restore, &microcode, image)?;
        let len = image.body().len().next_multiple_of(PAGE);
        restore.zero(0, PAGE);
        restore.sync_for_device(0, PAGE);
        microcode.zero(0, len);
        microcode.write_bytes(0, image.body());
        microcode.sync_for_device(0, len);
        Ok(Self {
            restore,
            microcode,
            len: len as u64,
        })
    }
}

/// How a ring is put aside: see [`Rings`](crate::Rings).
#[derive(Debug, Clone, Copy)]
struct Aside {
    record: u64,
    amble: u64,
    /// The microcode knows the record.
    told: bool,
}

/// The ring and up to `N` submissions of up to `S` streams each.
#[derive(Debug)]
pub struct Queue<D, const N: usize, const S: usize = 4> {
    chip: &'static Chip,
    base: u64,
    ring: WordRing<D, u32>,
    shared: D,
    /// With the first ring.
    code: Option<Code<D>>,
    aside: Option<Aside>,
    timeline: Timeline<u32>,
    /// The highest number the fence has reached.
    reached: u64,
    /// The number the fence holds once the ring has run dry.
    emitted: u32,
    records: [Option<Record<S>>; N],
    /// Index of the oldest record.
    first: usize,
    /// Outstanding records.
    len: usize,
    /// The table after everything in the ring has run.
    current: Table,
    /// The table after everything *known* to have run.
    resident: Table,
    /// The write pointer has to be written again.
    undelivered: bool,
    /// The controller has the ring running.
    pub(crate) live: bool,
}

/// Words one submission takes at most.
#[must_use]
pub const fn words(streams: usize) -> usize {
    // To be put aside: where to, what runs afterwards, the table, the offer.
    let aside = 2 + pm4::SAVE + 4 + 6 + 2 + 5;
    aside
        + 3 * 2
        + 4
        + pm4::SWITCH
        + 2
        + 4
        + 2 * 2
        + 4 * streams
        + 4 * 2
        + 2
        + 5
        + 2
        + 5
        + 5
        + 3 * 2
}

impl<D: DmaBuffer, const N: usize, const S: usize> Queue<D, N, S> {
    /// `N` submissions always fit in the ring, so only `N` limits them.
    const FITS: () = assert!(
        N > 0 && S > 0 && S < 256 && N * words(S) + 64 < RING_WORDS as usize,
        "too many submissions of too many streams for the ring"
    );

    /// Lay the queue out in `pages` with the globals at `base` in every
    /// space, and load the microcode. `timeline` names its points.
    pub fn new(
        chip: &'static Chip,
        pages: Pages<D>,
        microcode: &Microcode<'_>,
        base: u64,
        timeline: u32,
    ) -> core::result::Result<Self, (Error, Pages<D>)> {
        const { Self::FITS };
        let check = || {
            check_buffer(&pages.ring, RING_BYTES)?;
            check_buffer(&pages.shared, PAGE)?;
            Code::check(&pages.restore, &pages.microcode, microcode)?;
            Ok(check_globals(chip, base, SPAN)?)
        };
        if let Err(e) = check() {
            return Err((e, pages));
        }
        let Pages {
            ring,
            shared,
            restore,
            microcode: code,
        } = pages;
        let code = Code::new(restore, code, microcode).ok();
        Ok(Self::lay_out(chip, (ring, shared, code), base, timeline))
    }
    /// The ring and its page at `base`, once they are checked.
    pub(crate) fn lay_out(
        chip: &'static Chip,
        (mut ring, mut shared, code): (D, D, Option<Code<D>>),
        base: u64,
        timeline: u32,
    ) -> Self {
        for (buf, len) in [(&mut ring, RING_BYTES), (&mut shared, PAGE)] {
            buf.zero(0, len);
            buf.sync_for_device(0, len);
        }
        Self {
            chip,
            base,
            ring: WordRing::new(ring, RING_WORDS, PAGE as u64).expect("size and alignment checked"),
            shared,
            code,
            aside: None,
            timeline: Timeline::new(timeline, 0),
            reached: 0,
            emitted: 0,
            records: [None; N],
            first: 0,
            len: 0,
            current: NOWHERE,
            resident: NOWHERE,
            undelivered: false,
            live: false,
        }
    }

    /// What every address space has to map before a submission names it, the
    /// kernel's own too. Or map it once in the upper half, if the SMMU
    /// serves that from `TTBR1`, as Linux does.
    pub fn globals(&self) -> impl Iterator<Item = Global> + use<D, N, S> {
        const READ: Prot = Prot::READ.with(Prot::PRIV);
        const DATA: Prot = Prot::RW.with(Prot::PRIV).with(Prot::NOEXEC);
        let code = self.code.as_ref();
        let code = code.map(|c| (c.restore.bus_addr(), c.microcode.bus_addr(), c.len));
        let page = PAGE as u64;
        let base = self.base;
        [
            (
                0,
                self.ring.bus_addr(),
                RING_BYTES as u64,
                READ.with(Prot::NOEXEC),
            ),
            (SHARED, self.shared.bus_addr(), page, DATA),
        ]
        .into_iter()
        // The microcode takes a lock in the list.
        .chain(code.map(|(restore, ..)| (RESTORE, restore, page, DATA)))
        .chain(code.map(|(_, body, len)| (UCODE, body, len, READ)))
        .map(move |(at, pa, len, prot)| Global {
            va: base + at,
            pa,
            len,
            prot,
        })
    }

    /// Give the memory back. The GPU must be powered down.
    ///
    /// # Panics
    ///
    /// Never: a queue of one's own has all of it.
    #[must_use]
    pub fn into_buffers(self) -> Pages<D> {
        let (ring, shared, code) = self.into_parts();
        let code = code.expect("a queue has its microcode");
        Pages {
            ring,
            shared,
            restore: code.restore,
            microcode: code.microcode,
        }
    }
    pub(crate) fn into_parts(self) -> (D, D, Option<Code<D>>) {
        (self.ring.into_buffer(), self.shared, self.code)
    }

    /// Let the GPU put this ring aside in the memory at `record`, and run
    /// the packets at `amble` afterwards.
    pub(crate) const fn set_aside(&mut self, record: u64, amble: u64) {
        self.aside = Some(Aside {
            record,
            amble,
            told: false,
        });
    }

    pub(crate) const fn ring_va(&self) -> u64 {
        self.base
    }
    pub(crate) const fn microcode_va(&self) -> u64 {
        self.base + UCODE
    }
    pub(crate) const fn restore_va(&self) -> u64 {
        self.base + RESTORE
    }
    /// Where BR and BV store their read pointers.
    pub(crate) const fn read_va(&self) -> [u64; 2] {
        [self.shared_va(READ_BR), self.shared_va(READ_BV)]
    }
    const fn shared_va(&self, word: usize) -> u64 {
        self.base + SHARED + word as u64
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
    ///
    /// Once this has returned a point the submission is in the ring. A
    /// device that has left meanwhile shows as `delivered: false` here, and
    /// as [`Error::Gone`] from [`flush`](Self::flush).
    #[inline]
    pub fn submit<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bell: &Doorbell<M>,
        table: Table,
        streams: &[Stream],
    ) -> Result<Submitted> {
        self.submit_to(b, Some(bell), table, streams)
    }
    /// The same. Without `bell` the ring is not the one that runs, and the
    /// core hears of it later.
    #[inline]
    pub(crate) fn submit_to<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bell: Option<&Doorbell<M>>,
        table: Table,
        streams: &[Stream],
    ) -> Result<Submitted> {
        if !self.live {
            return Err(Invalid::Asleep.into());
        }
        if streams.len() > S {
            let have = streams.len();
            return Err(Invalid::Streams { have, max: S }.into());
        }
        for s in streams {
            s.check(self.chip)?;
        }
        if (0..self.len).any(|i| self.record(i).stage == Stage::Queued) {
            return Err(Invalid::Replay.into());
        }
        if self.len == N {
            return Err(Invalid::Full.into());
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
        let delivered = matches!(self.publish(b, bell), Ok(true));
        Ok(Submitted { point, delivered })
    }

    /// Put record `i` in the ring.
    #[inline]
    fn emit(&mut self, i: usize) {
        let r = *self.record(i);
        let (fence, fence_bv) = (self.shared_va(FENCE), self.shared_va(FENCE_BV));
        let started = self.shared_va(STARTED);
        let started_bv = self.shared_va(STARTED_BV);
        let switch = r.table != self.current;
        let before = self.emitted;
        let seqno = <u32 as Counter>::truncate(r.seqno);
        let table = self.shared_va(TABLE);
        let mut w = self
            .ring
            .batch(words(S) as u32)
            .expect("N submissions fit in the ring");
        if let Some(a) = &mut self.aside {
            if !a.told {
                w.extend(pm4::threads(BR));
                w.extend(pm4::save_to(a.record));
                a.told = true;
            }
            w.extend(pm4::amble(a.amble));
        }
        w.extend(pm4::threads(BOTH));
        w.extend(pm4::marker(pm4::MARK_BUSY));
        w.extend(pm4::threads(BR));
        if switch {
            w.extend(pm4::switch_table(fence, before, r.table.ttbr0, r.table.tag));
            if self.aside.is_some() {
                w.extend(pm4::store_table(table, r.table.ttbr0, r.table.tag));
            }
        }
        w.extend(pm4::store(started, seqno));
        w.extend(pm4::threads(BV));
        w.extend(pm4::store(started_bv, seqno));
        w.extend(pm4::threads(BOTH));
        w.extend(pm4::marker(pm4::MARK_STREAMS));
        for s in &r.streams[..usize::from(r.count)] {
            w.extend(pm4::indirect_buffer(s.va, s.dwords));
        }
        w.extend(pm4::marker(pm4::MARK_STREAMS_END));
        w.extend(pm4::threads(BR));
        w.extend(pm4::event(pm4::PC_CCU_INVALIDATE_DEPTH));
        w.extend(pm4::event(pm4::PC_CCU_INVALIDATE_COLOR));
        w.extend(pm4::threads(BV));
        w.extend(pm4::fence(fence_bv, seqno, false));
        w.extend(pm4::threads(BR));
        w.extend(pm4::wait_timestamp(fence_bv, seqno));
        w.extend(pm4::fence(fence, seqno, true));
        // What follows may still be unread when the fence is seen.
        let end = w.position();
        w.extend(pm4::threads(BOTH));
        w.extend(pm4::marker(pm4::MARK_IDLE));
        w.extend(pm4::threads(BR));
        if self.aside.is_some() {
            w.extend(pm4::threads(BOTH));
            w.extend(pm4::give_way());
        }
        w.commit().expect("no more words than asked for");
        self.record_mut(i).stage = Stage::Emitted { end };
        self.current = r.table;
        self.emitted = seqno;
    }

    fn publish<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bell: Option<&Doorbell<M>>,
    ) -> Result<bool> {
        let mut sent = Ok(true);
        self.ring.publish(b, |tail| {
            sent = bell.map_or(Ok(false), |bell| bell.ring(index(tail)));
        });
        self.undelivered = sent != Ok(true);
        sent
    }

    /// Write the write pointer again until the GMU lets it through. Returns
    /// at once if it already has. If this times out the GMU is stuck:
    /// recover.
    pub async fn flush<H, M>(&mut self, hal: &H, bell: &Doorbell<M>) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        if !self.undelivered {
            return Ok(());
        }
        let mut wait = wait::Paced::start(hal, Wait::Doorbell, bell.bound);
        while !bell.ring(index(self.ring.published()))? {
            wait.not_yet_unread().await?;
        }
        self.undelivered = false;
        wait.ready(());
        Ok(())
    }

    // ---- completion ------------------------------------------------------

    fn word(&self, at: usize) -> u32 {
        self.shared.sync_for_cpu(at, 4);
        self.shared.read_u32_le(at)
    }

    /// Look at the fence.
    #[inline]
    fn observe<B: Barrier + ?Sized>(&mut self, b: &B) {
        let raw = self.word(FENCE);
        // What it vouches for is read after it.
        b.fence(Fence::DmaRead);
        let ahead = <u32 as Counter>::ahead(raw, self.reached);
        // A number that was never emitted is left alone.
        if ahead <= self.timeline.issued() - self.reached {
            self.reached += ahead;
        }
        for i in 0..self.len {
            let r = self.record(i);
            if let Stage::Emitted { end } = r.stage
                && r.seqno <= self.reached
            {
                self.resident = r.table;
                if end > self.ring.head() {
                    let _taken = self.ring.release(end);
                }
            }
        }
    }

    /// The oldest submission, if it has finished. Call until `None`. After
    /// that everything a finished submission wrote may be read.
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
            Stage::Emitted { .. } if self.live && r.seqno <= self.reached => Outcome::Done,
            _ => return None,
        };
        self.records[self.first] = None;
        self.first = (self.first + 1) % N;
        self.len -= 1;
        self.timeline.observe(<u32 as Counter>::truncate(r.seqno));
        Some(Completion {
            point: self.point(r.seqno),
            outcome,
        })
    }

    const fn point(&self, seqno: u64) -> Point {
        Point {
            timeline: self.timeline.id(),
            seqno,
        }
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
    #[must_use]
    pub fn running<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<u64> {
        if !self.live {
            return None;
        }
        self.observe(b);
        let r = (0..self.len).map(|i| self.record(i));
        r.filter(|r| matches!(r.stage, Stage::Emitted { .. }))
            .find(|r| r.seqno > self.reached)
            .map(|r| r.seqno)
    }

    /// May the GPU walk this table, now or later?
    ///
    /// The space that ran last counts until the *end* of a submission in
    /// another one has been seen: the switch itself is only a ring entry.
    #[must_use]
    pub fn holds(&self, table: Table) -> bool {
        let same = |t: Table| t.ttbr0 == table.ttbr0;
        let waits = |i| {
            let r = self.record(i);
            !matches!(r.stage, Stage::Settled(_)) && same(r.table)
        };
        same(self.resident) || same(self.current) || (0..self.len).any(waits)
    }

    // ---- recovery --------------------------------------------------------

    /// Decide what becomes of everything outstanding. The GPU must have been
    /// aborted, or have lost its power. Returns the submission that failed.
    ///
    /// Those whose number the fence has reached are done. The next one fails
    /// with `fault`, if it had started. The rest wait for
    /// [`replay`](Self::replay) and keep their numbers.
    ///
    /// Give `ttbr0` only for a page fault that
    /// [stalled](crate::SmmuFault::is_stalled): that names the space. If it
    /// is not the space of the submission that was running, that one fails as
    /// collateral.
    ///
    /// `Ok(None)` with submissions outstanding means the ring itself or the
    /// GMU is at fault. Give up after a few such recoveries in a row, because
    /// a replay may end the same way.
    ///
    /// Calling it again changes nothing.
    pub fn settle<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        fault: Fault,
        ttbr0: Option<u64>,
    ) -> Result<Option<Point>> {
        self.sort(b, Some((fault, ttbr0)))
    }
    /// The same for a ring that was not the one that failed: what had
    /// started runs again.
    pub(crate) fn spare<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<()> {
        self.sort(b, None).map(|_| ())
    }
    fn sort<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        failed: Option<(Fault, Option<u64>)>,
    ) -> Result<Option<Point>> {
        if self.live {
            return Err(Invalid::State.into());
        }
        let emitted = |s: Stage| matches!(s, Stage::Emitted { .. });
        if !(0..self.len).any(|i| emitted(self.record(i).stage)) {
            return Ok(None);
        }
        self.observe(b);
        let reached = self.reached;
        // Whichever thread was further. A number that was never emitted says
        // nothing.
        let most = self.timeline.issued() - reached;
        let begun = [STARTED, STARTED_BV].map(|word| {
            let ahead = <u32 as Counter>::ahead(self.word(word), reached);
            if ahead <= most { ahead } else { 0 }
        });
        let started = reached + begun[0].max(begun[1]);
        let mut guilty = None;
        for i in 0..self.len {
            let r = self.record_mut(i);
            if !emitted(r.stage) {
                continue;
            }
            r.stage = if r.seqno <= reached {
                Stage::Settled(Outcome::Done)
            } else if let Some((fault, ttbr0)) = failed
                && guilty.is_none()
                && r.seqno <= started
            {
                guilty = Some(r.seqno);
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
        Ok(guilty.map(|seqno| self.point(seqno)))
    }

    /// Emit what [`settle`](Self::settle) left over, in the old order. A
    /// submission that `keep` refuses is dropped; refuse those whose space
    /// is gone. As with [`submit`](Self::submit), `false` asks for a
    /// [`flush`](Self::flush).
    pub fn replay<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bell: &Doorbell<M>,
        keep: impl FnMut(Point, Table) -> bool,
    ) -> Result<bool> {
        self.replay_to(b, Some(bell), keep)
    }
    /// The same, as [`submit_to`](Self::submit_to).
    pub(crate) fn replay_to<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bell: Option<&Doorbell<M>>,
        mut keep: impl FnMut(Point, Table) -> bool,
    ) -> Result<bool> {
        if !self.live {
            return Err(Invalid::Asleep.into());
        }
        for i in 0..self.len {
            let r = *self.record(i);
            if r.stage != Stage::Queued {
                continue;
            }
            if keep(self.point(r.seqno), r.table) {
                self.emit(i);
            } else {
                self.record_mut(i).stage = Stage::Settled(Outcome::Dropped);
            }
        }
        Ok(matches!(self.publish(b, bell), Ok(true)))
    }

    // ---- for the controller ----------------------------------------------

    /// Start over at ring index 0, in the kernel's table, as the GPU does
    /// after power-up. Refused while submissions are in the ring.
    pub(crate) fn restart(&mut self, kernel: Table) -> Result<()> {
        if (0..self.len).any(|i| matches!(self.record(i).stage, Stage::Emitted { .. })) {
            return Err(Invalid::Busy.into());
        }
        self.ring.reset();
        self.undelivered = false;
        // The last number emitted, whether it ended or was given up: the
        // first switch waits for it.
        let last = (0..self.len)
            .map(|i| self.record(i))
            .filter(|r| r.stage == Stage::Queued)
            .map(|r| r.seqno - 1)
            .next()
            .unwrap_or(self.timeline.issued());
        self.reached = last;
        self.emitted = <u32 as Counter>::truncate(last);
        for word in [FENCE, FENCE_BV, STARTED, STARTED_BV] {
            self.shared.write_u32_le(word, self.emitted);
        }
        for word in [READ_BR, READ_BV, PROBE] {
            self.shared.write_u32_le(word, 0);
        }
        self.shared.write_u64_le(TABLE, kernel.ttbr0);
        self.shared.write_u32_le(TABLE + 8, kernel.tag);
        if let Some(a) = &mut self.aside {
            a.told = false;
        }
        self.shared.sync_for_device(0, PAGE);
        // Nothing to restore before the list is made.
        if let Some(c) = &mut self.code {
            c.restore.zero(0, PAGE);
            c.restore.sync_for_device(0, PAGE);
        }
        (self.current, self.resident) = (kernel, kernel);
        Ok(())
    }

    /// The power has gone, and with it every reference to a table.
    pub(crate) fn unplug(&mut self) {
        self.live = false;
        (self.current, self.resident) = (NOWHERE, NOWHERE);
    }

    /// Kernel packets. Not a submission.
    pub(crate) fn command<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bell: &Doorbell<M>,
        packets: impl IntoIterator<Item = u32>,
    ) -> Result<bool> {
        let mut w = self.ring.batch(32).expect("the ring was just reset");
        w.extend(packets);
        w.commit().expect("kernel packets are short");
        self.publish(b, Some(bell))
    }

    /// Tell the microcode where to put this ring, and offer to stop here
    /// (`a8xx_preempt_start()`): the GPU may leave the ring before anything
    /// is submitted to it.
    pub(crate) fn introduction(&mut self) -> impl Iterator<Item = u32> + use<D, N, S> {
        let told = self.aside.as_mut().map(|a| {
            a.told = true;
            let first = pm4::threads(BR).into_iter().chain(pm4::save_to(a.record));
            let then = pm4::amble(a.amble).into_iter().chain(pm4::threads(BOTH));
            first.chain(then).chain(pm4::give_way())
        });
        told.into_iter().flatten()
    }

    /// The write pointer, and the table the ring was left in.
    pub(crate) const fn tail(&self) -> u32 {
        index(self.ring.published())
    }
    pub(crate) fn table_now(&self) -> Table {
        self.shared.sync_for_cpu(TABLE, 12);
        Table {
            ttbr0: self.shared.read_u64_le(TABLE),
            tag: self.shared.read_u32_le(TABLE + 8),
        }
    }
    /// The core got the write pointer with the record.
    pub(crate) const fn handed_over(&mut self) {
        self.undelivered = false;
    }

    /// Has BR consumed the whole ring? Only true to say while the last thing
    /// in it came from [`command`](Self::command)
    /// (`adreno_isidle()`).
    pub(crate) fn drained<B: Barrier + ?Sized>(&mut self, b: &B) -> bool {
        let raw = self.word(READ_BR);
        b.fence(Fence::DmaRead);
        raw == index(self.ring.published()) && self.ring.release_index(raw)
    }

    pub(crate) const fn probe_va(&self) -> u64 {
        self.shared_va(PROBE)
    }
    pub(crate) fn probe(&self) -> u32 {
        self.word(PROBE)
    }

    pub(crate) fn remember(&mut self, read: impl FnMut(Pipe, u32) -> u32) {
        if let Some(c) = &mut self.code {
            remember(self.chip, &mut c.restore, read);
        }
    }
}

/// Fill the list of registers to restore with what they hold now
/// (`gen8_patch_pwrup_reglist()`). `read` gets a pipe and a register's
/// number.
pub(crate) fn remember<D: DmaBuffer>(
    chip: &Chip,
    mem: &mut D,
    mut read: impl FnMut(Pipe, u32) -> u32,
) {
    let mut at = 16;
    let mut put = |mem: &mut D, words: &[u32]| {
        for w in words {
            mem.write_u32_le(at, *w);
            at += 4;
        }
    };
    let (mut early, mut late, mut banked) = (0u32, 0u32, 0u32);
    for reg in chip.ifpc_list() {
        put(mem, &[reg, read(Pipe::None, reg)]);
        early += 1;
    }
    for reg in chip.restore_list() {
        put(mem, &[reg, read(Pipe::None, reg)]);
        late += 1;
    }
    for (pipe, reg) in chip.banked_list() {
        put(mem, &[(pipe as u32) << 12, reg, read(pipe, reg)]);
        banked += 1;
    }
    // Behind a lock of three words that nobody holds.
    mem.write_u32_le(12, early | late << 8 | banked << 16);
    mem.sync_for_device(0, PAGE);
}

/// The page holds the lists of every chip.
const _: () = {
    let mut i = 0;
    while i < crate::chip::CHIPS.len() {
        let c = &crate::chip::CHIPS[i];
        let pairs = c.restore_ifpc.len() + c.protect.len() + c.restore.len() + 20;
        assert!(16 + pairs * 8 + c.restore_banked.len() * 7 * 12 <= PAGE);
        i += 1;
    }
};

const fn index(position: u64) -> u32 {
    (position % RING_WORDS as u64) as u32
}
