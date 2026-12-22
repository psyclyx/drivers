//! Carrying decisions out, and hearing what the firmware has to say.

use super::group::{Group, Groups, Handle, Phase};
use super::plan::{Before, Candidate, Class, plan};
use super::wait::SyncWait;
use super::{OnSlot, Slot};
use crate::ctrl::Controller;
use crate::error::{Error, Fault as Broke, Invalid, Result, Wait};
use crate::fault;
use crate::fw::layout::Blocks;
use crate::heap::oom::Passes;
use crate::iface::{
    self, CsConfig, CsException, CsReq, CsStatusWait, CsgEpReq, CsgReq, CsgStatusState,
};
use crate::iface::{CsStatusBlockedReason, blocked_reason};
use crate::mmu::Space;
use crate::regs::exception;
use crate::request::{Level, Toggle};
use gpu::{Access, Cause, Fault, Scope};
use hw::{Barrier, Bound, DmaBuffer, Fence, Hal, Instant, Mmio};

const STATE: Level = Level::of(CsgReq::STATE);
const EP_CFG: Toggle = Toggle::of(CsgReq::EP_CFG);
const STATUS: Toggle = Toggle::of(CsgReq::STATUS_UPDATE);
const SYNC_UPDATE: Toggle = Toggle::of(CsgReq::SYNC_UPDATE);
const IDLE: Toggle = Toggle::of(CsgReq::IDLE);
const NO_PROGRESS: Toggle = Toggle::of(CsgReq::PROGRESS_TIMER_EVENT);
const GROUP_EVENTS: Toggle = SYNC_UPDATE.and(IDLE).and(NO_PROGRESS);

const RUN: Level = Level::of(CsReq::STATE);
const FATAL: Toggle = Toggle::of(CsReq::FATAL);
const FAULT: Toggle = Toggle::of(CsReq::FAULT);
const OOM: Toggle = Toggle::of(CsReq::TILER_OOM);
const PROTECTED: Toggle = Toggle::of(CsReq::PROTM_PEND);
const QUEUE_EVENTS: Toggle = FATAL.and(FAULT).and(OOM).and(PROTECTED);

/// What [`Controller::tick`] leaves the caller with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tick {
    /// Call again at this time at the latest, whatever happens.
    pub next: Instant,
    /// Nothing on a slot has work. A hint that the GPU could be suspended:
    /// the caller knows whether more is coming.
    pub idle: bool,
    /// What the firmware said since the last [`Seen`]. The interrupt that
    /// belongs to it may still come, with nothing left to tell.
    pub seen: Seen,
}

/// What an interrupt turned out to mean.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[must_use = "`tick` asks for a call to Controller::tick"]
pub struct Seen {
    /// Call [`Controller::tick`] now.
    pub tick: bool,
    /// Some sync object changed, or it is known now how far a queue has got.
    /// Which is not said: call [`Controller::poll_jobs`] for each queue with
    /// jobs in flight, look at other objects that matter, and call
    /// [`Controller::wake`].
    pub sync: bool,
    /// The firmware says that every group on a slot is idle.
    pub idle: bool,
    /// A queue ran out of tiler heap: see [`Controller::out_of_memory`].
    pub memory: bool,
}

impl Seen {
    pub(crate) const NOTHING: Self = Self {
        tick: false,
        sync: false,
        idle: false,
        memory: false,
    };
    pub(crate) const fn or(self, o: Self) -> Self {
        Self {
            tick: self.tick | o.tick,
            sync: self.sync | o.sync,
            idle: self.idle | o.idle,
            memory: self.memory | o.memory,
        }
    }
}

/// A queue whose tiler waits for heap memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OutOfMemory {
    /// The group.
    pub group: Handle,
    /// The queue.
    pub queue: u8,
    /// The address space of the heap.
    pub space: u64,
    /// Address of the heap context. The stream chose it: look it up, do not
    /// trust it.
    pub context: u64,
    /// The render pass counters.
    pub passes: Passes,
}

const fn ended(cause: Cause, scope: Scope, code: u64) -> Fault {
    Fault { cause, scope, code }
}

impl<M: Mmio, D: DmaBuffer, const N: usize, const Q: usize> Controller<M, D, N, Q> {
    // ---- one slot's words --------------------------------------------------------

    fn csg(&self, k: usize) -> Blocks {
        self.fw.layout().map_or(Blocks::default(), |l| l.csg[k])
    }
    fn cs(&self, k: usize, q: usize) -> Blocks {
        self.fw.layout().map_or(Blocks::default(), |l| l.cs[k][q])
    }
    fn group_words(&self, k: usize) -> (u32, u32) {
        let b = self.csg(k);
        (
            self.fw.get(b.input, iface::CSG_REQ).raw(),
            self.fw.get(b.output, iface::CSG_ACK).raw(),
        )
    }
    fn queue_words(&self, k: usize, q: usize) -> (u32, u32) {
        let b = self.cs(k, q);
        (
            self.fw.get(b.input, iface::CS_REQ).raw(),
            self.fw.get(b.output, iface::CS_ACK).raw(),
        )
    }
    /// Slots the firmware has and the driver uses.
    fn slot_count(&self) -> usize {
        self.fw.layout().map_or(0, |l| l.groups.into())
    }

    /// Say which queues of a slot have new requests, then ring.
    /// linux: kbase `kbase_csf_ring_cs_kernel_doorbell()`
    fn ring_queues<B: Barrier>(&mut self, b: &B, k: usize, queues: u32) {
        let csg = self.csg(k);
        b.fence(Fence::DmaWrite);
        let req = self.fw.get(csg.input, iface::CSG_DB_REQ);
        let ack = self.fw.get(csg.output, iface::CSG_DB_ACK);
        let req = Toggle(queues).ask(req, ack);
        self.fw.set(csg.input, iface::CSG_DB_REQ, req);
        self.fw.ring_groups(b, 1 << k);
    }

    // ---- requests -----------------------------------------------------------------

    /// Note a request and write it. [`settle`](Self::settle) rings.
    fn ask(&mut self, k: usize, state: Option<u32>, toggles: Toggle) {
        let (req, ack) = self.group_words(k);
        let mut new = toggles.ask(req, ack);
        let mut asked = toggles.mask();
        if let Some(state) = state {
            new = STATE.set(new, state);
            asked |= STATE.mask();
        }
        if let Some(on) = &mut self.sched.slots[k] {
            on.asked |= asked;
        }
        let input = self.csg(k).input;
        self.fw.set(input, iface::CSG_REQ, CsgReq(new));
    }

    /// Slots whose requests have no answer yet.
    fn unanswered(&self) -> u32 {
        let mut open = 0;
        for (k, on) in self.sched.slots.iter().enumerate() {
            if let Some(on) = on.filter(|on| on.asked != 0) {
                let (req, ack) = self.group_words(k);
                if (req ^ ack) & on.asked != 0 {
                    open |= 1 << k;
                }
            }
        }
        open
    }

    /// How long the noted requests may take. A group that holds on to its
    /// slot is the firmware's to deal with first.
    fn patience(&self) -> Bound {
        let cfg = self.gpu.config();
        let leaving = |(k, on): (usize, &Option<OnSlot>)| {
            on.is_some_and(|on| on.asked & STATE.mask() != 0)
                && STATE.get(self.group_words(k).0) == CsgReq::STATE_SUSPEND
        };
        if self.sched.slots.iter().enumerate().any(leaving) {
            cfg.suspend()
        } else {
            cfg.timeouts.group
        }
    }

    /// Have every noted request answered and act on the answers. Returns the
    /// slots that did not answer in time.
    ///
    /// linux: `csgs_upd_ctx_apply_locked()`
    async fn settle<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
    ) -> Result<u32> {
        let asked = |s: &Self| {
            (0..N)
                .filter(|&k| s.sched.slots[k].is_some_and(|o| o.asked != 0))
                .fold(0u32, |m, k| m | 1 << k)
        };
        let waiting = asked(self);
        if waiting == 0 {
            return Ok(0);
        }
        self.fw.ring_groups(hal, waiting);
        let bound = self.patience();
        let this = &*self;
        let r = this
            .fw
            .answered(hal, Wait::GroupState, bound, |_| this.unanswered() == 0)
            .await;
        let late = match r {
            Ok(()) => 0,
            Err(Error::Timeout { .. }) => self.unanswered(),
            Err(e) => return Err(e),
        };
        // What the answers describe was written before them.
        hal.fence(Fence::DmaRead);
        for k in 0..N {
            if waiting & !late & 1 << k != 0 {
                self.landed(hal, groups, k)?;
            }
        }
        Ok(late)
    }

    /// [`settle`](Self::settle), where no answer means the firmware is
    /// stuck.
    async fn settled<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
    ) -> Result<()> {
        let bound = self.patience();
        if self.settle(hal, groups).await? != 0 {
            return Err(Error::Timeout {
                waiting_for: Wait::GroupState,
                timeout: hw::error::Timeout::new(bound.limit),
            });
        }
        Ok(())
    }

    /// Slot `k` has answered everything.
    ///
    /// linux: `csg_slot_sync_state_locked()`
    fn landed<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        k: usize,
    ) -> Result<()> {
        let Some(on) = &mut self.sched.slots[k] else {
            return Ok(());
        };
        let (asked, i) = (on.asked, on.group);
        on.asked = 0;
        let state = STATE.get(self.group_words(k).1);
        let saved = asked & STATE.mask() != 0 && state == CsgReq::STATE_SUSPEND;
        // Nowhere else: after a start the words are still those of whoever
        // was here before.
        let described = saved || asked & STATUS.mask() != 0;
        let unsure = described && self.read_queues(groups, k, i);
        if unsure && !saved {
            // Once per look, not per tick: the answer may be that the group
            // is idle, which asks for a tick.
            // linux: kbase kbase_csf_csg_update_status() rings too
            if self.sched.look_at.is_none() {
                self.fw.ring_page(hal, k + 1);
                let soon = hal.now().saturating_add(self.gpu.config().period);
                self.sched.look_again(soon);
            }
        }
        if asked & STATE.mask() == 0 {
            return Ok(());
        }
        let Some(g) = groups.entries[i].as_mut() else {
            return Ok(());
        };
        let next = match (g.phase, state) {
            (Phase::Starting, CsgReq::STATE_START | CsgReq::STATE_RESUME) => Phase::Running,
            (Phase::Suspending, CsgReq::STATE_SUSPEND) => Phase::Saved,
            (Phase::Ending, CsgReq::STATE_TERMINATE) => Phase::Over,
            // The firmware lost track. What it would save now may be wrong.
            _ => return Err(Broke::GroupState(state).into()),
        };
        g.phase = next;
        if next != Phase::Running {
            self.leave(hal, groups, k, i)?;
        }
        Ok(())
    }

    /// The group in slot `k` is off it.
    ///
    /// linux: `group_unbind_locked()`, `cs_slot_reset_locked()`
    fn leave<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        k: usize,
        i: usize,
    ) -> Result<()> {
        // Last words first: they belong to this group and to no other.
        let r = self.slot_events(hal, groups, k);
        self.vacate(groups, k, i);
        // `EXTRACT` is final for now, whatever it was before.
        self.sched.seen.sync = true;
        r
    }
    fn vacate<const G: usize>(&mut self, groups: &mut Groups<D, Q, G>, k: usize, i: usize) {
        if let Some(on) = self.sched.slots[k].take() {
            self.mmu.unpin(on.space);
        }
        let Some(g) = groups.entries[i].as_mut() else {
            return;
        };
        // The firmware asks again when the group is back.
        g.oom = 0;
        g.slot = None;
        g.left = Some(self.gpu.mark());
        g.durable = false;
        let present = g.present();
        for q in (0..Q).filter(|q| present & 1 << q != 0) {
            let input = self.cs(k, q).input;
            let req = self.fw.get(input, iface::CS_REQ).raw();
            let req = CsReq(RUN.set(req, CsReq::STATE_STOP));
            self.fw.set(input, iface::CS_REQ, req);
        }
    }

    /// Which queues of slot `k` have nothing to do, and why. True if the
    /// firmware calls the group idle and yet a queue seems to have unread
    /// work: then one of the two is out of date.
    ///
    /// linux: `cs_slot_sync_queue_state_locked()`; kbase
    /// `group_on_slot_is_idle()`
    fn read_queues<const G: usize>(
        &self,
        groups: &mut Groups<D, Q, G>,
        k: usize,
        i: usize,
    ) -> bool {
        let Some(g) = groups.entries[i].as_mut() else {
            return false;
        };
        let state = self.fw.get(self.csg(k).output, iface::CSG_STATUS_STATE);
        let mut unsure = false;
        (g.idle, g.waits) = (0, [None; Q]);
        for (q, queue) in g.queues.iter().enumerate() {
            let Some(queue) = queue else { continue };
            let out = self.cs(k, q).output;
            // Work that is still running makes a queue neither.
            if self.fw.get(out, iface::CS_STATUS_SCOREBOARDS) != 0 {
                continue;
            }
            let reason = self.fw.get(out, iface::CS_STATUS_BLOCKED_REASON);
            match reason.get(CsStatusBlockedReason::REASON) {
                blocked_reason::UNBLOCKED if queue.insert() == queue.extract() => {
                    g.idle |= 1 << q;
                }
                blocked_reason::UNBLOCKED => unsure |= state.is_set(CsgStatusState::IDLE),
                blocked_reason::SYNC_WAIT => {
                    let wait: CsStatusWait = self.fw.get(out, iface::CS_STATUS_WAIT);
                    g.idle |= 1 << q;
                    g.waits[q] = Some(SyncWait::new(
                        wait,
                        self.fw.get(out, iface::CS_STATUS_WAIT_SYNC_POINTER),
                        self.fw.get(out, iface::CS_STATUS_WAIT_SYNC_VALUE),
                        self.fw.get(out, iface::CS_STATUS_WAIT_SYNC_VALUE_HI),
                    ));
                }
                _ => {}
            }
        }
        unsure
    }

    // ---- events --------------------------------------------------------------------

    /// Everything heard and not yet told. Any call may hear something on
    /// the way, so ask after [`suspend`](Self::suspend),
    /// [`detach`](Self::detach) and [`recover`](Self::recover) too.
    pub const fn news(&mut self) -> Seen {
        core::mem::replace(&mut self.sched.seen, Seen::NOTHING)
    }

    /// Hear what the firmware wants to say about slot `k`.
    ///
    /// linux: `sched_process_csg_irq_locked()`
    pub(crate) fn slot_events<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        k: usize,
    ) -> Result<()> {
        let mut seen = Seen::NOTHING;
        let Some(i) = self.sched.slots.get(k).copied().flatten().map(|o| o.group) else {
            return Ok(());
        };
        let csg = self.csg(k);
        let (req, ack) = self.group_words(k);
        let raised = self.fw.get(csg.output, iface::CSG_IRQ_REQ);
        let known = self.fw.get(csg.input, iface::CSG_IRQ_ACK);
        // Before any queue is looked at: an event raised while we look then
        // interrupts again instead of being taken for this one.
        self.fw.set(csg.input, iface::CSG_IRQ_ACK, raised);
        hal.fence(Fence::Full);
        let events = GROUP_EVENTS.pending(req, ack);
        if events != 0 {
            let req = CsgReq(GROUP_EVENTS.acknowledge(req, ack));
            self.fw.set(csg.input, iface::CSG_REQ, req);
        }
        seen.sync = events & SYNC_UPDATE.mask() != 0;
        seen.tick = events & (IDLE.mask() | NO_PROGRESS.mask()) != 0;
        if events & NO_PROGRESS.mask() != 0
            && let Some(g) = groups.entries[i].as_mut()
        {
            g.fail(ended(Cause::Hang, Scope::Group, 0));
        }
        self.sched.seen = self.sched.seen.or(seen);
        let mut ring = 0;
        let mut queues = raised ^ known;
        while queues != 0 {
            let q = queues.trailing_zeros() as usize;
            queues &= queues - 1;
            if q < Q {
                self.queue_events(groups, k, i, q, &mut ring)?;
            }
        }
        if ring != 0 {
            self.ring_queues(hal, k, ring);
        } else if events != 0 || raised != known {
            self.fw.ring_groups(hal, 1 << k);
        }
        Ok(())
    }

    /// linux: `cs_slot_process_irq_locked()`
    fn queue_events<const G: usize>(
        &mut self,
        groups: &mut Groups<D, Q, G>,
        k: usize,
        i: usize,
        q: usize,
        ring: &mut u32,
    ) -> Result<()> {
        let mut seen = Seen::NOTHING;
        let at = self.cs(k, q);
        let (req, ack) = self.queue_words(k, q);
        let events = QUEUE_EVENTS.pending(req, ack);
        let Some(group) = groups.entries[i].as_mut() else {
            return Ok(());
        };
        let what = |e: CsException, info: u64, scope| {
            let code = e.get(CsException::EXCEPTION_TYPE) as u8;
            let cause = fault::cause(code, info, Access::Unknown);
            ended(cause, scope, e.raw().into())
        };
        let mut broken = None;
        if events & FATAL.mask() != 0 {
            let e: CsException = self.fw.get(at.output, iface::CS_FATAL);
            let info = self.fw.get(at.output, iface::CS_FATAL_INFO);
            group.fail(what(e, info, Scope::Group));
            seen.tick = true;
            // The second one is the firmware on itself.
            // linux: kbase handle_fatal_event()
            let kind = e.get(CsException::EXCEPTION_TYPE) as u8;
            if matches!(
                kind,
                exception::CS_UNRECOVERABLE | exception::CSF_FW_INTERNAL_ERROR
            ) {
                broken = Some(Broke::Unrecoverable(e.raw()));
            }
        }
        if events & FAULT.mask() != 0 {
            let e: CsException = self.fw.get(at.output, iface::CS_FAULT);
            let info = self.fw.get(at.output, iface::CS_FAULT_INFO);
            group.warnings[q] = Some(what(e, info, Scope::Work));
            *ring |= 1 << q;
        }
        if events & PROTECTED.mask() != 0 {
            // Refused: this driver never enters protected mode.
            group.fail(ended(
                Cause::Command,
                Scope::Group,
                CsReq::PROTM_PEND.shift.into(),
            ));
            seen.tick = true;
        }
        if events & OOM.mask() != 0 {
            // Not acknowledged here. The tiler would go on with the chunk
            // address of last time.
            group.oom |= 1 << q;
            seen.memory = true;
        }
        let done = FATAL.and(FAULT);
        if events & done.mask() != 0 {
            let req = CsReq(done.acknowledge(req, ack));
            self.fw.set(at.input, iface::CS_REQ, req);
        }
        self.sched.seen = self.sched.seen.or(seen);
        broken.map_or(Ok(()), |why| Err(why.into()))
    }

    // ---- getting on ------------------------------------------------------------------

    /// Fill in slot `k` for group `i` and note the request to start it.
    ///
    /// linux: `csg_slot_prog_locked()`, `cs_slot_prog_locked()`
    fn program<const G: usize>(
        &mut self,
        groups: &mut Groups<D, Q, G>,
        k: usize,
        i: usize,
        space: Slot,
        priority: u8,
    ) -> Result<()> {
        let g = groups.entries[i].as_mut().ok_or(Invalid::Handle)?;
        let place = g.place.ok_or(Invalid::State)?;
        for (q, queue) in g.queues.iter_mut().enumerate() {
            let Some(queue) = queue else { continue };
            queue.rewind();
            let pages = self.fw.pages_va(place, q)?;
            let input = self.cs(k, q).input;
            let config = CsConfig(0)
                .with(CsConfig::PRIORITY, queue.priority().into())
                .with(CsConfig::USER_DOORBELL, k as u32 + 1);
            self.fw.set(input, iface::CS_BASE, queue.ring());
            self.fw.set(input, iface::CS_SIZE, queue.size());
            self.fw.set(input, iface::CS_USER_INPUT, pages);
            let output = pages + iface::CS_USER_OUTPUT_PAGE as u64;
            self.fw.set(input, iface::CS_USER_OUTPUT, output);
            self.fw.set(input, iface::CS_CONFIG, config);
            self.fw.set(input, iface::CS_ACK_IRQ_MASK, CsReq(!0));
            self.fw.set(input, iface::CS_TILER_HEAP_START, 0);
            self.fw.set(input, iface::CS_TILER_HEAP_END, 0);
            // An event nobody answered belongs to whoever was here before.
            let (req, ack) = self.queue_words(k, q);
            let req = CsReq(RUN.set(QUEUE_EVENTS.acknowledge(req, ack), CsReq::STATE_START))
                .with(CsReq::IDLE_SYNC_WAIT, 1)
                .with(CsReq::IDLE_EMPTY, 1);
            self.fw.set(input, iface::CS_REQ, req);
        }
        let queues = g.present();
        let e = g.endpoints;
        let state = if g.phase == Phase::Saved {
            CsgReq::STATE_RESUME
        } else {
            CsgReq::STATE_START
        };
        let csg = self.csg(k);
        let endpoints = CsgEpReq(0)
            .with(CsgEpReq::COMPUTE_EP, e.max_compute.into())
            .with(CsgEpReq::FRAGMENT_EP, e.max_fragment.into())
            .with(CsgEpReq::TILER_EP, e.max_tiler.min(1).into())
            .with(CsgEpReq::PRIORITY, priority.into());
        let saved = self.fw.state_va(place)?;
        self.fw.set(csg.input, iface::CSG_ALLOW_COMPUTE, e.compute);
        self.fw
            .set(csg.input, iface::CSG_ALLOW_FRAGMENT, e.fragment);
        self.fw.set(csg.input, iface::CSG_ALLOW_OTHER, e.tiler);
        self.fw.set(csg.input, iface::CSG_EP_REQ, endpoints);
        self.fw
            .set(csg.input, iface::CSG_CONFIG, space.index().into());
        self.fw.set(csg.input, iface::CSG_SUSPEND_BUF, saved);
        // No protected suspend buffer: protected mode is refused.
        self.fw.set(csg.input, iface::CSG_PROTM_SUSPEND_BUF, 0);
        self.fw.set(csg.input, iface::CSG_ACK_IRQ_MASK, CsgReq(!0));
        let req = self.fw.get(csg.input, iface::CSG_DB_REQ);
        let ack = self.fw.get(csg.output, iface::CSG_DB_ACK);
        let req = Toggle(queues).ask(req, ack);
        self.fw.set(csg.input, iface::CSG_DB_REQ, req);
        self.sched.slots[k] = Some(OnSlot {
            group: i,
            space,
            priority,
            asked: 0,
        });
        g.slot = Some(k as u8);
        g.phase = Phase::Starting;
        self.ask(k, Some(state), EP_CFG);
        Ok(())
    }

    /// Ask the group in slot `k` to go.
    fn dismiss<const G: usize>(&mut self, groups: &mut Groups<D, Q, G>, k: usize, save: bool) {
        let Some(g) = self.sched.slots[k].and_then(|o| groups.entries[o.group].as_mut()) else {
            return;
        };
        let state = if save {
            g.phase = Phase::Suspending;
            CsgReq::STATE_SUSPEND
        } else {
            g.phase = Phase::Ending;
            CsgReq::STATE_TERMINATE
        };
        self.ask(k, Some(state), Toggle(0));
    }

    // ---- the tick ---------------------------------------------------------------------

    /// Decide who runs and make it so. Call it when [`Seen::tick`] or a
    /// wake-up says so, and by [`Tick::next`] at the latest: an interrupt
    /// is only a hint, and this looks at everything itself.
    ///
    /// `peek` reads a sync object for a queue that is off its slot: the
    /// space it is in, and the wait. `None` if there is nothing readable at
    /// that address, in which case the queue goes on a slot and the firmware
    /// finds out.
    ///
    /// linux: `tick_work()`
    pub async fn tick<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        peek: impl Fn(u64, &SyncWait) -> Option<u64>,
    ) -> Result<Tick> {
        self.running()?;
        let r = self.turn(hal, groups, &peek).await;
        r.map_err(|e| self.fail(hal, e))
    }

    async fn turn<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        peek: &impl Fn(u64, &SyncWait) -> Option<u64>,
    ) -> Result<Tick> {
        if self.sched.look_at.is_some_and(|at| at <= hal.now()) {
            self.sched.look_at = None;
            self.sched.seen.sync = true;
        }
        // What came before.
        self.mmu.stop_faulted(hal, &mut self.gpu).await?;
        self.settled(hal, groups).await?;
        self.sched.seen.idle |= self.fw.global_events()?;
        for k in 0..N {
            self.slot_events(hal, groups, k)?;
        }
        // That is what this call is for.
        self.sched.seen.tick = false;
        // How things stand.
        for k in 0..N {
            if self.sched.slots[k].is_some() {
                self.ask(k, None, STATUS);
            }
        }
        self.settled(hal, groups).await?;
        self.wake(groups, peek);

        let now = hal.now();
        let rotate = now >= self.sched.rotate_at;
        let candidates = self.candidates(groups);
        let slots = self.slot_count() as u8;
        let spaces = self.mmu.count() as usize;
        let plan = plan::<N>(&candidates, slots, spaces, rotate);

        // Round one: leave, and change priorities.
        for (k, before) in plan.before.iter().enumerate() {
            match *before {
                Before::Keep => {}
                Before::Suspend => self.dismiss(groups, k, true),
                Before::Terminate => self.dismiss(groups, k, false),
                Before::Priority(p) => self.reprioritise(k, p),
            }
        }
        self.settled(hal, groups).await?;

        // Round two: take the free slots.
        let mut again = false;
        for (k, start) in plan.start.iter().enumerate() {
            let Some(start) = start else { continue };
            let i = start.candidate;
            let Some(g) = groups.entries[i].as_ref().filter(|g| g.usable()) else {
                continue;
            };
            let key = g.space.ok_or(Invalid::State)?;
            match self.mmu.bind(hal, &mut self.gpu, key).await? {
                Some(space) if self.mmu.pin(space) => {
                    self.program(groups, k, i, space, start.priority)?;
                }
                // A faulted space still holds a slot. It is gone by the next
                // tick.
                _ => again = true,
            }
        }
        self.settled(hal, groups).await?;

        if rotate {
            for (i, turn) in plan.rotated(&candidates, self.sched.next_turn) {
                if let Some(g) = groups.entries[i].as_mut() {
                    g.turn = turn;
                }
                self.sched.next_turn = turn + 1;
            }
        }
        self.deadlines(hal, plan.contended, again, rotate).await?;
        let mut next = if again || plan.contended {
            self.sched.rotate_at.min(self.sched.ping_at)
        } else {
            self.sched.ping_at
        };
        if let Some(at) = self.sched.look_at {
            next = next.min(at);
        }
        Ok(Tick {
            next: if again { now } else { next },
            idle: plan.all_idle && !again,
            seen: self.news(),
        })
    }

    async fn deadlines<H: Hal>(
        &mut self,
        hal: &H,
        contended: bool,
        again: bool,
        rotated: bool,
    ) -> Result<()> {
        let now = hal.now();
        let cfg = *self.gpu.config();
        if rotated && (contended || again) {
            self.sched.rotate_at = now.saturating_add(cfg.period);
        }
        if now >= self.sched.ping_at {
            self.fw.ping(hal).await?;
            self.sched.ping_at = now.saturating_add(cfg.ping);
        }
        Ok(())
    }

    fn candidates<const G: usize>(&self, groups: &Groups<D, Q, G>) -> [Candidate; G] {
        core::array::from_fn(|i| match &groups.entries[i] {
            Some(g) => Candidate {
                class: g.class,
                space: g.space().unwrap_or(0),
                on: g.slot.map(|s| {
                    let on = self.sched.slots[usize::from(s)];
                    (s, on.map_or(0, |o| o.priority))
                }),
                idle: g.is_idle(),
                usable: g.usable(),
                turn: g.turn,
            },
            None => Candidate {
                class: Class::Low,
                space: 0,
                on: None,
                idle: true,
                usable: false,
                turn: 0,
            },
        })
    }

    fn reprioritise(&mut self, k: usize, priority: u8) {
        let input = self.csg(k).input;
        let e: CsgEpReq = self.fw.get(input, iface::CSG_EP_REQ);
        let e = e.with(CsgEpReq::PRIORITY, priority.into());
        self.fw.set(input, iface::CSG_EP_REQ, e);
        if let Some(on) = &mut self.sched.slots[k] {
            on.priority = priority;
        }
        self.ask(k, None, EP_CFG);
    }

    /// The CPU changed a sync object, and the change has reached memory. The
    /// firmware does not notice by itself, but looks at every pending wait
    /// when a doorbell rings. Otherwise as [`wake`](Self::wake).
    ///
    /// linux: kbase `kbase_csf_event_signal()`
    pub fn signalled<B: Barrier, const G: usize>(
        &self,
        b: &B,
        groups: &mut Groups<D, Q, G>,
        peek: impl Fn(u64, &SyncWait) -> Option<u64>,
    ) -> bool {
        if self.running().is_ok() {
            self.fw.ring(b);
        }
        self.wake(groups, peek)
    }

    /// Look at the sync objects that groups off their slots wait for. True
    /// if one of them can run again: tick then. Call it when a sync object
    /// changed on the GPU ([`Seen::sync`]). The firmware only watches for
    /// groups on slots.
    ///
    /// linux: `sync_upd_work()`
    pub fn wake<const G: usize>(
        &self,
        groups: &mut Groups<D, Q, G>,
        peek: impl Fn(u64, &SyncWait) -> Option<u64>,
    ) -> bool {
        let mut woke = false;
        for g in groups.iter_mut().filter(|g| g.slot.is_none()) {
            let Some(space) = g.space() else { continue };
            let usable = g.usable();
            for (q, wait) in g.waits.iter_mut().enumerate() {
                if let Some(w) = wait
                    && peek(space, w).is_none_or(|v| w.over(v))
                {
                    *wait = None;
                    g.idle &= !(1 << q);
                    woke |= usable;
                }
            }
        }
        woke
    }

    // ---- work ---------------------------------------------------------------------------

    /// Queue `queue` of a group has new work, or may have. Rings its
    /// doorbell if the group is on a slot. True if [`tick`](Self::tick)
    /// should be called because it is not.
    ///
    /// linux: `queue_run_job()`, `group_schedule_locked()`
    #[inline]
    pub fn kick<B: Barrier, const G: usize>(
        &mut self,
        b: &B,
        groups: &mut Groups<D, Q, G>,
        group: Handle,
        queue: usize,
    ) -> Result<bool> {
        self.running()?;
        let i = groups.index(group)?;
        let g = groups.entries[i].as_mut().ok_or(Invalid::Handle)?;
        if g.queues.get(queue).is_none_or(Option::is_none) {
            return Err(Invalid::Queue.into());
        }
        // More work does not help a queue that is stuck on a sync object.
        if g.waits[queue].is_none() {
            g.idle &= !(1 << queue);
        }
        if let Some(k) = g.slot {
            self.fw.ring_page(b, usize::from(k) + 1);
            return Ok(false);
        }
        Ok(g.usable() && !g.is_idle())
    }

    // ---- tiler heap -----------------------------------------------------------------------

    /// The next queue that waits for heap memory. Decide with
    /// [`Heap::answer`](crate::heap::Heap::answer) and tell
    /// [`answer`](Self::answer).
    ///
    /// linux: `group_process_tiler_oom()`
    pub fn out_of_memory<const G: usize>(&self, groups: &Groups<D, Q, G>) -> Option<OutOfMemory> {
        self.running().ok()?;
        for (k, on) in self.sched.slots.iter().enumerate() {
            let Some(i) = on.map(|o| o.group) else {
                continue;
            };
            let g = groups.entries[i].as_ref()?;
            if g.oom == 0 || !g.usable() {
                continue;
            }
            let q = g.oom.trailing_zeros() as usize;
            let out = self.cs(k, q).output;
            return Some(OutOfMemory {
                group: groups.handle(i),
                queue: q as u8,
                space: g.space()?,
                context: self.fw.get(out, iface::CS_HEAP_ADDRESS),
                passes: Passes {
                    started: self.fw.get(out, iface::CS_HEAP_VT_START),
                    tiled: self.fw.get(out, iface::CS_HEAP_VT_END),
                    finished: self.fw.get(out, iface::CS_HEAP_FRAG_END),
                },
            });
        }
        None
    }

    /// Answer it: a chunk as
    /// [`chunk_pointer`](crate::heap::oom::chunk_pointer) makes it, or
    /// `None` to let the firmware find another way. `false` if the group
    /// left its slot meanwhile: the chunk was not handed over, put it back.
    /// The firmware asks again when the group returns.
    pub fn answer<B: Barrier, const G: usize>(
        &mut self,
        barrier: &B,
        groups: &mut Groups<D, Q, G>,
        what: &OutOfMemory,
        chunk: Option<u64>,
    ) -> Result<bool> {
        self.running()?;
        let index = groups.index(what.group)?;
        let group = groups.entries[index].as_mut().ok_or(Invalid::Handle)?;
        let q = usize::from(what.queue);
        let Some(k) = group
            .slot
            .map(usize::from)
            .filter(|_| group.oom & 1 << q != 0)
        else {
            return Ok(false);
        };
        let input = self.cs(k, q).input;
        let chunk = chunk.unwrap_or(0);
        self.fw.set(input, iface::CS_TILER_HEAP_START, chunk);
        self.fw.set(input, iface::CS_TILER_HEAP_END, chunk);
        // The answer is in place before the firmware is told of it.
        barrier.fence(Fence::DmaWrite);
        let (req, ack) = self.queue_words(k, q);
        let req = CsReq(OOM.acknowledge(req, ack));
        self.fw.set(input, iface::CS_REQ, req);
        group.oom &= !(1 << q);
        self.ring_queues(barrier, k, 1 << q);
        Ok(true)
    }

    // ---- coming and going --------------------------------------------------------------------

    /// Let the firmware have a group's memory and the scheduler its work.
    /// The group must be in the table. If the future is dropped, call it
    /// again, or [`detach`](Self::detach).
    ///
    /// linux: `panthor_group_create()`
    pub async fn attach<H: Hal, T: DmaBuffer, const C: usize, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        group: Handle,
        space: &mut Space<T, C>,
    ) -> Result<()> {
        self.running()?;
        if space.fault().is_some() {
            return Err(Invalid::SpaceFaulted.into());
        }
        let size = self.fw.iface()?.suspend_size;
        let features = self.fw.iface()?.queues;
        let i = groups.index(group)?;
        let g = groups.entries[i].as_mut().ok_or(Invalid::Handle)?;
        if g.mapped || g.doomed || g.space().is_some_and(|s| s != space.id()) {
            return Err(Invalid::State.into());
        }
        if g.present() == 0 || g.present() >> features != 0 {
            return Err(Invalid::Queue.into());
        }
        let state = g.state_extent(size)?;
        let pages = g.page_extents();
        // The firmware caches this memory. No stale CPU line may land on it.
        g.state.sync_for_device(0, state.len as usize);
        let place = match g.place {
            Some(p) => p,
            None => self.fw.take_place()?,
        };
        g.place = Some(place);
        g.space = Some(space.key());
        let r = self
            .fw
            .map_place(hal, &mut self.gpu, &mut self.mmu, place, state, pages)
            .await;
        r.map_err(|e| self.fail(hal, e))?;
        g.mapped = true;
        g.turn = self.sched.turn();
        Ok(())
    }

    /// End a group and take its memory back from the GPU. Afterwards
    /// [`Groups::remove`] returns it. If this fails or is dropped, call it
    /// again, after a recovery if need be. It also works while the GPU does
    /// nothing: asleep, without power, or right after a reset.
    ///
    /// linux: `panthor_group_destroy()`, `group_release_work()`
    pub async fn detach<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        group: Handle,
    ) -> Result<()> {
        if self.gpu.busy() {
            self.running()?;
        }
        let i = groups.index(group)?;
        let g = groups.entries[i].as_mut().ok_or(Invalid::Handle)?;
        g.doomed = true;
        let r = self.expel(hal, groups, i).await;
        r.map_err(|e| self.fail(hal, e))
    }

    async fn expel<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        i: usize,
    ) -> Result<()> {
        let slot = |g: &Groups<D, Q, G>| g.entries[i].as_ref().and_then(|g| g.slot);
        if slot(groups).is_some() {
            self.mmu.stop_faulted(hal, &mut self.gpu).await?;
            // It may still be starting. A slot takes one request at a time.
            self.settled(hal, groups).await?;
        }
        if let Some(k) = slot(groups) {
            self.dismiss(groups, k.into(), false);
            self.settled(hal, groups).await?;
        }
        let Some(g) = groups.entries[i].as_mut() else {
            return Ok(());
        };
        let Some(place) = g.place else { return Ok(()) };
        // What the group wrote is in the caches. Written back later, it would
        // land in whatever the pages are by then. Taking its memory out of the
        // firmware's space flushes all of it.
        self.fw
            .free_place(hal, &mut self.gpu, &mut self.mmu, place)
            .await?;
        (g.mapped, g.place, g.space) = (false, None, None);
        g.phase = Phase::Over;
        Ok(())
    }

    /// End a group that the caller found at fault. It goes at the next tick.
    pub fn condemn<const G: usize>(
        &mut self,
        groups: &mut Groups<D, Q, G>,
        group: Handle,
        fault: Fault,
    ) -> Result<()> {
        let i = groups.index(group)?;
        if let Some(g) = groups.entries[i].as_mut() {
            g.fail(fault);
        }
        Ok(())
    }

    // ---- everyone off --------------------------------------------------------------------------

    /// Save or end every group on a slot. No answer is an error.
    pub(crate) async fn clear_slots<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
    ) -> Result<()> {
        self.settled(hal, groups).await?;
        for k in 0..N {
            self.dismiss_fairly(groups, k);
        }
        self.settled(hal, groups).await
    }

    fn dismiss_fairly<const G: usize>(&mut self, groups: &mut Groups<D, Q, G>, k: usize) {
        if let Some(on) = self.sched.slots[k] {
            let save = groups.entries[on.group].as_ref().is_some_and(Group::usable);
            self.dismiss(groups, k, save);
        }
    }

    /// The same for a GPU that is about to be reset: whoever cannot be
    /// saved is ended, whoever cannot be ended is given up, and what was
    /// saved is flushed.
    ///
    /// linux: `panthor_sched_suspend()`
    pub(crate) async fn evacuate<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
    ) -> Result<()> {
        // Groups get seconds to leave their slots. Firmware that does not
        // answer at all has had its time.
        // linux: kbase pings after a request that got no answer, too
        let r = if self.sched.slots.iter().all(Option::is_none) {
            Ok(())
        } else {
            match self.fw.ping(hal).await {
                Ok(()) => self.save_slots(hal, groups).await,
                silent => silent,
            }
        };
        // Whatever the firmware says to all this, finished jobs may have
        // left their results in the caches, and the reset empties them.
        self.gpu.flush(hal).await?;
        r
    }
    async fn save_slots<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
    ) -> Result<()> {
        // One slot that will not be shut is no reason to give up everyone.
        let r = self.mmu.stop_faulted(hal, &mut self.gpu).await;
        // One that does not even answer the last request cannot be saved.
        let mut stuck = self.settle(hal, groups).await?;
        for k in 0..N {
            if stuck & 1 << k == 0 {
                self.dismiss_fairly(groups, k);
            }
        }
        stuck = self.settle(hal, groups).await?;
        if stuck != 0 {
            for k in 0..N {
                if stuck & 1 << k == 0 {
                    continue;
                }
                if let Some(g) = self.sched.slots[k].and_then(|o| groups.entries[o.group].as_mut())
                {
                    // The firmware is well and this group is not.
                    g.fail(ended(Cause::Hang, Scope::Group, 0));
                }
                self.dismiss(groups, k, false);
            }
            self.settle(hal, groups).await?;
        }
        r
    }

    /// Settle which saved groups survive what comes next, a reset or the
    /// loss of power: those whose state has reached memory.
    pub(crate) fn seal<const G: usize>(&self, groups: &mut Groups<D, Q, G>) {
        for g in groups.iter_mut().filter(|g| g.phase == Phase::Saved) {
            if !g.durable {
                if g.left.is_some_and(|m| self.gpu.saved(m)) {
                    g.durable = true;
                } else {
                    g.fail(ended(Cause::Collateral, Scope::Group, 0));
                    g.phase = Phase::Over;
                }
            }
        }
    }

    /// The slots are gone, and with them whoever was still on one.
    pub(crate) fn abandon_slots<const G: usize>(&mut self, groups: &mut Groups<D, Q, G>) {
        for k in 0..N {
            if let Some(on) = self.sched.slots[k] {
                if let Some(g) = groups.entries[on.group].as_mut() {
                    g.fail(ended(Cause::Collateral, Scope::Group, 0));
                    g.phase = Phase::Over;
                }
                self.vacate(groups, k, on.group);
            }
        }
    }
}
