//! Waiting for others and telling them, without the host: the hardware
//! fences of `qcom,hw-fence` (`gen8_hwsched_create_hw_fence()`,
//! `_submit_hw_fence()`).
//!
//! The table of fences has a driver of its own, which the caller holds. Here
//! a fence is a number that the firmware looks up there.
//!
//! What the firmware did not get to do, the host has to: a fence comes back
//! from [`Scheduler::signalled`] either as signalled by the firmware, or as
//! the caller's to signal.
use super::{Bell, Context, Open, Piece, Scheduler, Stage};
use crate::gmu::Gmu;
use crate::hfi::{Ack, Message};
use crate::queue::PAGE;
use crate::{Fault as DeviceFault, Invalid, Result, Unsupported};
use core::time::Duration;
use gpu::{Counter, Point};
use hw::time::{Instant, ms};
use hw::{Barrier, BusAddr, DmaBuffer, Mmio};

/// Fences a submission can wait for.
pub const AFTER: usize = 4;
/// Fences of all contexts that the firmware can have to signal at a time.
/// The vendor's kernel lets 20 go without an answer.
pub const SIGNALS: usize = 16;
/// How long the firmware may take to answer (`HW_FENCE_SLEEP_MS`).
const ANSWER: Duration = ms(200);

/// The fence driver's memory for the GPU, and what the firmware needs beside
/// it.
#[derive(Debug)]
pub struct FencePages<D> {
    /// Where the fence driver has the queues of the GPU's client.
    pub at: BusAddr,
    /// Bytes there, in whole pages.
    pub bytes: usize,
    /// Entries of the table (`qcom,hw-fence-table-entries`).
    pub entries: u32,
    /// One page for each context, for the firmware. As the contexts' own
    /// pages.
    pub contexts: D,
}

/// Something to wait for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dependency {
    /// A fence of the table. The fence driver has to know that the GPU waits
    /// for it, and to keep it until the submission is done.
    Fence {
        /// Its number there.
        handle: u32,
        /// The context it was made with.
        context: u64,
        /// The number it was made with.
        seqno: u64,
        /// It is known to be signalled.
        signalled: bool,
    },
    /// Work of this scheduler, in any context.
    Point(Context, Point),
}

/// A fence for the firmware to signal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Signal {
    /// Its number in the table.
    pub handle: u32,
    /// The context it was made with. Its number there has to be the lower
    /// half of the point's.
    pub context: u64,
}

/// A fence that [`Scheduler::signalled`] gives back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Signalled {
    /// Which.
    pub signal: Signal,
    /// The point it was for.
    pub point: Point,
    /// The firmware has passed it on. If not, signal it yourself.
    pub done: bool,
}

/// The firmware asks whether fences have been signalled without its having
/// noticed (`F2H_MSG_SYNCOBJ_QUERY`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Query {
    pub(super) slot: u16,
    /// The number of the wait.
    pub(super) wait: u32,
    pub(super) asked: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Progress {
    /// Its work waits for `resume`.
    Queued,
    /// The request, and when its answer is overdue.
    Sent(u32, Instant),
    Taken,
    Done,
    /// The caller's.
    Left,
}

#[derive(Debug, Clone, Copy)]
pub(super) struct Pending {
    slot: u16,
    point: Point,
    signal: Signal,
    progress: Progress,
}

/// Has a counter that the firmware moves come to `number`? Neither can be
/// ahead of `last`, the last number given out.
pub(crate) const fn passed(number: u32, raw: u32, last: u32) -> bool {
    let given = last.wrapping_sub(number);
    given < 1 << 31 && raw.wrapping_sub(number) <= given
}

fn low(seqno: u64) -> u32 {
    <u32 as Counter>::truncate(seqno)
}

impl<const S: usize> Piece<S> {
    pub(super) fn dependencies(&self) -> impl Iterator<Item = Dependency> + '_ {
        self.after.iter().flatten().copied()
    }
}

impl<D: DmaBuffer, const C: usize, const N: usize, const S: usize> Scheduler<D, C, N, S> {
    /// Does the firmware wait for fences and signal them? Known once it has
    /// started: it may be too old. Then wait and signal by software.
    #[must_use]
    pub const fn has_fences(&self) -> bool {
        self.fences_on
    }

    pub(crate) const fn wants_fences(&self) -> bool {
        self.fences.is_some()
    }

    /// Fences that the firmware has yet to signal. The fence driver's queue
    /// must have room for one more than that before the next
    /// [`signal_at`](Self::signal_at).
    #[must_use]
    pub fn signalling(&self) -> usize {
        self.signals.iter().flatten().count()
    }

    fn header(&self, slot: usize, word: usize) -> u32 {
        let mem = &self.slots[slot].mem;
        mem.sync_for_cpu(word * 4, 4);
        mem.read_u32_le(word * 4)
    }
    /// Has the firmware seen the end of this wait?
    pub(super) fn over(&self, slot: usize, wait: u32) -> bool {
        passed(
            wait,
            self.header(slot, super::SYNCED),
            self.opened(slot).waits,
        )
    }
    /// Is one of the context's waits not over?
    pub(super) fn waits(&self, slot: usize) -> bool {
        let last = self.opened(slot).waits;
        !passed(last, self.header(slot, super::SYNCED), last)
    }
    /// Will this work still run, or is it running?
    fn unfinished(&self, slot: u16, turn: u32, point: Point) -> bool {
        let at = usize::from(slot);
        if self.slots[at].turn != turn || self.slots[at].open.is_none() {
            return false;
        }
        let reached = self.opened(at).reached;
        let mut all = self.records.iter().flatten();
        all.any(|r| {
            let same = r.slot == slot && r.seqno == point.seqno;
            same && r.seqno > reached && !matches!(r.stage, Stage::Settled(_))
        })
    }
    pub(super) fn check_after(&self, after: &[Dependency]) -> Result<()> {
        if after.is_empty() {
            return Ok(());
        }
        if !self.fences_on {
            return Err(Unsupported::Fences.into());
        }
        if after.len() > AFTER {
            let have = after.len();
            return Err(Invalid::Dependencies { have, max: AFTER }.into());
        }
        for d in after {
            if let Dependency::Point(context, point) = d
                && let Ok(i) = self.at(*context)
            {
                self.check_point(i, *point)?;
            }
        }
        Ok(())
    }
    fn check_point(&self, slot: usize, point: Point) -> Result<()> {
        let t = &self.opened(slot).timeline;
        if point.timeline != t.id() || point.seqno == 0 || point.seqno > t.issued() {
            return Err(Invalid::Point.into());
        }
        Ok(())
    }
    /// Does anything that waits name this context by its number? Then
    /// nobody else may have the number.
    pub(super) fn is_awaited(&self, slot: usize) -> bool {
        let mut waiting = self.records.iter().flatten().filter(|r| {
            r.stage == Stage::Sent && r.wait.is_some_and(|w| !self.over(usize::from(r.slot), w))
        });
        waiting.any(|r| {
            r.dependencies()
                .any(|d| matches!(d, Dependency::Point(c, _) if usize::from(c.slot) == slot))
        })
    }
    /// `struct hfi_syncobj`.
    pub(super) fn describe(&self, d: Dependency) -> [u32; 8] {
        /// `GMU_SYNCOBJ_FLAG_*`.
        const OWN: u32 = 1 << 0;
        const SIGNALLED: u32 = 1 << 1;
        let (handle, context, seqno, flags) = match d {
            Dependency::Fence {
                handle,
                context,
                seqno,
                signalled,
            } => (
                handle,
                context,
                seqno,
                if signalled { SIGNALLED } else { 0 },
            ),
            Dependency::Point(c, p) => {
                let open = self.unfinished(c.slot, c.turn, p);
                let flags = OWN | if open { 0 } else { SIGNALLED };
                (0, u64::from(c.slot) + 1, u64::from(low(p.seqno)), flags)
            }
        };
        let high = |v: u64| (v >> 32) as u32;
        [
            8,
            handle,
            context as u32,
            high(context),
            seqno as u32,
            high(seqno),
            flags,
            0,
        ]
    }

    /// Have the firmware signal a fence once `point` of the context is done.
    /// Each later one of a context has to be for a later point.
    ///
    /// `false`: the point is done already, or will not run any more, and the
    /// fence is the caller's to signal. Otherwise it comes back from
    /// [`signalled`](Self::signalled).
    pub fn signal_at<B, M, E, const R: usize>(
        &mut self,
        b: &B,
        gmu: &mut Gmu<'_, E, R>,
        bell: &Bell<M>,
        (context, point): (Context, Point),
        signal: Signal,
        now: Instant,
    ) -> Result<bool>
    where
        B: Barrier + ?Sized,
        M: Mmio,
        E: DmaBuffer,
    {
        if !self.live {
            return Err(Invalid::Asleep.into());
        }
        if !self.fences_on {
            return Err(Unsupported::Fences.into());
        }
        let i = self.at(context)?;
        self.check_point(i, point)?;
        if point.seqno <= self.opened(i).signalled {
            return Err(Invalid::Order.into());
        }
        self.observe(b);
        if !self.unfinished(context.slot, context.turn, point) {
            return Ok(false);
        }
        let open = self.opened(i);
        if !open.registered || open.closing.is_some() {
            return Err(Invalid::Unregistered.into());
        }
        let mut all = self.records.iter().flatten();
        if all.any(|r| r.stage == Stage::Queued) {
            return Err(Invalid::Replay.into());
        }
        let free = self.signals.iter().position(Option::is_none);
        let free = free.ok_or(Invalid::Full)?;
        let mut p = Pending {
            slot: context.slot,
            point,
            signal,
            progress: Progress::Queued,
        };
        p.send(b, gmu, bell, now)?;
        self.signals[free] = Some(p);
        self.opened_mut(i).signalled = point.seqno;
        Ok(true)
    }

    /// The next fence that needs nothing more from the firmware. Call until
    /// `None` whenever you [`poll`](Self::poll), and after
    /// [`settle`](Self::settle), [`resume`](crate::Controller::resume) and a
    /// loss of power.
    pub fn signalled<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Signalled> {
        self.see_signals();
        let done = |p: &Option<Pending>| {
            p.is_some_and(|p| matches!(p.progress, Progress::Done | Progress::Left))
        };
        let i = self.signals.iter().position(done)?;
        let p = self.signals[i].take()?;
        // What the counter vouches for is read after it.
        b.fence(hw::Fence::DmaRead);
        Some(Signalled {
            signal: p.signal,
            point: p.point,
            done: p.progress == Progress::Done,
        })
    }
    /// See what the firmware has passed on.
    fn see_signals(&mut self) {
        for i in 0..SIGNALS {
            let Some(p) = self.signals[i] else { continue };
            if !matches!(p.progress, Progress::Sent(..) | Progress::Taken) {
                continue;
            }
            let slot = usize::from(p.slot);
            let last = low(self.opened(slot).signalled);
            if passed(
                low(p.point.seqno),
                self.header(slot, super::SIGNALLED),
                last,
            ) && let Some(p) = &mut self.signals[i]
            {
                p.progress = Progress::Done;
            }
        }
    }
    /// The firmware will not signal any more. Which are left to do again?
    pub(super) fn sort_signals(&mut self) {
        self.see_signals();
        for i in 0..SIGNALS {
            let Some(mut p) = self.signals[i] else {
                continue;
            };
            if matches!(p.progress, Progress::Done | Progress::Left) {
                continue;
            }
            let turn = self.slots[usize::from(p.slot)].turn;
            p.progress = if self.unfinished(p.slot, turn, p.point) {
                Progress::Queued
            } else {
                Progress::Left
            };
            self.signals[i] = Some(p);
        }
    }
    /// The context goes.
    pub(super) fn leave_signals(&mut self, slot: usize) {
        self.see_signals();
        for p in self.signals.iter_mut().flatten() {
            if usize::from(p.slot) == slot && p.progress != Progress::Done {
                p.progress = Progress::Left;
            }
        }
    }
    /// Hand over again what is for work that runs again.
    pub(crate) fn hand_over_signals<B, M, E, const R: usize>(
        &mut self,
        b: &B,
        gmu: &mut Gmu<'_, E, R>,
        bell: &Bell<M>,
        now: Instant,
    ) -> Result<()>
    where
        B: Barrier + ?Sized,
        M: Mmio,
        E: DmaBuffer,
    {
        loop {
            // The firmware wants them in order.
            let queued = self.signals.iter_mut().flatten();
            let queued = queued.filter(|p| p.progress == Progress::Queued);
            let Some(p) = queued.min_by_key(|p| p.point.seqno) else {
                return Ok(());
            };
            p.send(b, gmu, bell, now)?;
        }
    }

    /// An answer about a fence. `false` if it is about something else.
    pub(super) fn acknowledged(&mut self, ack: &Ack) -> Result<bool> {
        let mut all = self.signals.iter_mut().flatten();
        let mine = |p: &&mut Pending| matches!(p.progress, Progress::Sent(r, _) if ack.answers(r));
        let Some(p) = all.find(mine) else {
            return Ok(false);
        };
        ack.done()?;
        p.progress = Progress::Taken;
        Ok(true)
    }
    /// Has the firmware not answered in time?
    pub(super) fn is_silent(&self, now: Instant) -> bool {
        let mut all = self.signals.iter().flatten();
        all.any(|p| matches!(p.progress, Progress::Sent(_, end) if now >= end))
    }

    /// Answer the firmware's [question](super::Event::Asked):
    /// `is_signalled` says so of [`Dependency::Fence`], from what the fence
    /// driver and the kernel's own fence know.
    pub fn answer<B, M, E, const R: usize>(
        &mut self,
        b: &B,
        gmu: &mut Gmu<'_, E, R>,
        bell: &Bell<M>,
        query: &Query,
        mut is_signalled: impl FnMut(&Dependency) -> bool,
    ) -> Result<()>
    where
        B: Barrier + ?Sized,
        M: Mmio,
        E: DmaBuffer,
    {
        let slot = usize::from(query.slot);
        // The question has gone with who asked it.
        if !self.live || self.slots[slot].open.is_none() {
            return Ok(());
        }
        self.observe(b);
        let mut waiting = self.records.iter().flatten();
        let r = waiting
            .find(|r| r.stage == Stage::Sent && r.slot == query.slot && r.wait == Some(query.wait));
        let Some(r) = r else {
            // The wait has ended since.
            if self.over(slot, query.wait) {
                return Ok(());
            }
            return Err(DeviceFault::Wait { number: query.wait }.into());
        };
        let mut yes = 0;
        for (i, d) in r.dependencies().enumerate() {
            let known = match d {
                Dependency::Fence { signalled, .. } => signalled || is_signalled(&d),
                Dependency::Point(c, p) => !self.unfinished(c.slot, c.turn, p),
            };
            yes |= u32::from(known) << i;
        }
        let m = Message::signalled(u32::from(query.slot) + 1, query.wait, yes & query.asked);
        gmu.queues.send(b, &m)?;
        bell.message();
        Ok(())
    }
}

impl Pending {
    fn send<B, M, E, const R: usize>(
        &mut self,
        b: &B,
        gmu: &mut Gmu<'_, E, R>,
        bell: &Bell<M>,
        now: Instant,
    ) -> Result<()>
    where
        B: Barrier + ?Sized,
        M: Mmio,
        E: DmaBuffer,
    {
        let Signal { handle, context } = self.signal;
        let number = u32::from(self.slot) + 1;
        let m = Message::signal(number, context, low(self.point.seqno), handle);
        let request = gmu.queues.send(b, &m)?;
        bell.message();
        self.progress = Progress::Sent(request, now + ANSWER);
        Ok(())
    }
}

impl Open {
    /// The number of the next wait.
    pub(super) const fn next_wait(&mut self) -> u32 {
        self.waits = self.waits.wrapping_add(1);
        self.waits
    }
}

/// Memory for the firmware's side of `contexts` contexts.
pub(super) const fn bytes(contexts: usize) -> usize {
    contexts * PAGE
}
