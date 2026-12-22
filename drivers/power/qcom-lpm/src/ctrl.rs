//! Linux lpm-levels.c and system_pm_rpm.c, split at the CPU suspend call.
use crate::{
    ClusterLevel, Encoding, Error, Fault, Instruction, Invalid, Level, Result,
    error::bus,
    regs::{TIMER_CONTROL_EN, TIMER_CTRL, TIMER_PENDING, TIMER_THRESHOLD, TIMER_VAL},
    wire::ticks,
};
use cpuidle::{Limits, Tracker, Vote, bit, mask};
use hw::{Barrier, Clock, Diag, Fence, Instant, Mmio, Reg, Sleep, lifecycle::enter};
use rpm::sleep::{Votes, Wake};

/// CPUs with one ordered table and optional RIMPS timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Group<'a> {
    /// Logical CPU mask including offline slots.
    pub members: u64,
    /// CPU modes, WFI first.
    pub levels: &'a [Level],
}

/// One parent power domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a, const G: usize> {
    /// Disjoint groups covering all logical CPU slots.
    pub groups: [Group<'a>; G],
    /// Parent modes in increasing depth order, default first.
    pub cluster: &'a [ClusterLevel],
    /// Firmware field layout.
    pub encoding: Encoding,
    /// Initially online CPUs.
    pub online: u64,
}

/// Caller context.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Scheduler idle.
    Idle,
    /// Scheduler idle while system suspend is in progress, inhibit RPM.
    Quiescing,
    /// System suspend, caller owns timer handling.
    Suspend,
}

/// One idle opportunity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Logical CPU number.
    pub cpu: usize,
    /// Suspend context.
    pub mode: Mode,
    /// CPU latency and earliest wake.
    pub limits: Limits,
    /// Deepest CPU index allowed by the governor.
    pub cpu_cap: u8,
    /// Deepest parent index allowed by the governor.
    pub cluster_cap: u8,
}

impl Request {
    /// Allow all states that meet these latency and deadline limits.
    #[must_use]
    pub const fn idle(cpu: usize, limits: Limits) -> Self {
        Self {
            cpu,
            limits,
            mode: Mode::Idle,
            cpu_cap: u8::MAX,
            cluster_cap: u8::MAX,
        }
    }
}
/// Preparation requested by an accepted vote.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// Logical CPU.
    pub cpu: usize,
    /// Timer and CPU table index.
    pub group: usize,
    /// Selected CPU level.
    pub level: u8,
    /// Selected parent level.
    pub cluster: u8,
    /// Enter timer broadcast before commit.
    pub broadcast: bool,
    /// Prepare RPM and wake controller before commit.
    pub notify: bool,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No timers owned.
    Attached,
    /// Timer handoff in progress. On error call stop to restore every bank.
    Handoff,
    /// Accepting idle and hotplug requests.
    Running,
    /// New CPU vote, waiting for commit or RPM preparation.
    Voted,
    /// Wake controller transaction in progress, can retry.
    Preparing,
    /// Ready for final mask and transport checks.
    Prepared,
    /// RPM has been notified, first wake owns replay.
    Sleeping,
    /// The first returning CPU still needs the shared wake snapshot.
    Waking,
    /// A timer release or an interrupted vote must finish before re-entry.
    Interrupted,
    /// Timer thresholds restored.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Handoff => Handoff,
        Running => Running,
        Voted => Configured,
        Preparing => Configured,
        Prepared => Configured,
        Sleeping => Running,
        Waking => Running,
        Interrupted => Configured,
        Stopped => Stopped,
    }
}
#[derive(Clone, Copy)]
struct Pending {
    plan: Plan,
    mode: Mode,
}
/// Domain-level state protected by the caller's lock.
pub struct Controller<'a, M, const N: usize, const G: usize> {
    regs: [Option<M>; G],
    cfg: Config<'a, G>,
    saved: [u32; G],
    armed: [bool; G],
    retiring: u64,
    cpus: Tracker<N>,
    pending: Option<Pending>,
    state: State,
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    let value = m.read(r);
    // The threshold is a full-width counter. Check presence against
    // CTRL before treating a saturated count as removal.
    if value == u32::MAX && (r.offset != TIMER_THRESHOLD.offset || m.read(TIMER_CTRL) == u32::MAX) {
        return Err(Error::Gone);
    }
    Ok(value)
}

fn program(
    m: &impl Mmio,
    h: &(impl Barrier + ?Sized),
    group: usize,
    reg: Reg<u32>,
    value: u32,
) -> Result<()> {
    m.write(reg, value);
    h.fence(Fence::DmaWrite);
    let mask = if reg.offset == TIMER_CTRL.offset {
        TIMER_CONTROL_EN
    } else {
        u32::MAX
    };
    if (read(m, reg)? ^ value) & mask != 0 {
        return Err(Error::Device(Fault::Timer(group)));
    }
    Ok(())
}

impl<'a, M: Mmio, const N: usize, const G: usize> Controller<'a, M, N, G> {
    /// Validate all tables and possible starting states before touching hardware.
    pub fn new(regs: [Option<M>; G], cfg: Config<'a, G>) -> Result<Self> {
        let cpus = Tracker::new(cfg.online).ok_or(Invalid::Topology)?;
        let enc = cfg.encoding;
        if !enc.valid()
            || cfg.cluster.is_empty()
            || cfg.cluster.len() > 256
            || cfg.cluster[0].notify
            || cfg.cluster[0].min_child != 0
            || cfg
                .cluster
                .iter()
                .skip(1)
                .any(|c| c.id & !enc.mask != 0 || c.min_child == 0)
        {
            return Err(Invalid::Levels.into());
        }
        let mut all = 0;
        for group in cfg.groups {
            if group.members == 0 || group.members & all != 0 {
                return Err(Invalid::Topology.into());
            }
            all |= group.members;
            let ls = group.levels;
            if ls.is_empty()
                || ls.len() > 256
                || ls[0].reset
                || ls[0].broadcast
                || ls[1..].iter().any(|l| enc.power(*l, None).is_none())
            {
                return Err(Invalid::Levels.into());
            }
        }
        if Some(all) != mask(N) {
            return Err(Invalid::Topology.into());
        }
        Ok(Self {
            regs,
            cfg,
            saved: [0; G],
            armed: [false; G],
            retiring: 0,
            cpus,
            pending: None,
            state: State::Attached,
        })
    }
    /// Current transition phase.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Online CPU mask.
    #[must_use]
    pub const fn online(&self) -> u64 {
        self.cpus.online()
    }
    /// CPUs with outstanding votes, including an uncommitted entry.
    #[must_use]
    pub const fn idle(&self) -> u64 {
        self.cpus.idle()
    }
    /// Acquire idle timers. Snapshot every bank before changing the first.
    /// If a threshold write fails, call [Self::stop] to undo partial handoff.
    /// linux: lpm-levels-of.c, add_rimps_tmr_register.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        for (i, m) in self.regs.iter().enumerate() {
            if let Some(m) = m {
                if read(m, TIMER_CTRL)? & TIMER_CONTROL_EN != 0 {
                    return Err(Invalid::Busy.into());
                }
                self.saved[i] = read(m, TIMER_THRESHOLD)?;
            }
        }
        enter(h, &mut self.state, State::Handoff);
        for (i, m) in self.regs.iter().enumerate() {
            if let Some(m) = m {
                let levels = self.cfg.groups[i].levels;
                program(
                    m,
                    h,
                    i,
                    TIMER_THRESHOLD,
                    ticks(u64::from(levels[levels.len() - 1].timing.minimum_us) * 1000),
                )?;
            }
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Change membership while affected groups have no active voters.
    pub fn set_online(&mut self, mask: u64) -> Result<()> {
        let diff = self.online() ^ mask;
        if self.state != State::Running
            || self
                .cfg
                .groups
                .iter()
                .any(|g| g.members & diff != 0 && g.members & self.idle() != 0)
        {
            return Err(Invalid::State.into());
        }
        if !self.cpus.set_online(mask) {
            return Err(Invalid::Topology.into());
        }
        Ok(())
    }
    fn index(&self, cpu: usize) -> Result<usize> {
        let flag = bit(cpu).ok_or(Invalid::Cpu(cpu))?;
        self.cfg
            .groups
            .iter()
            .position(|g| g.members & flag != 0)
            .ok_or(Invalid::Cpu(cpu).into())
    }
    fn parent(&self, now: Instant, req: Request, available: bool) -> u8 {
        let Some(vote) = self.cpus.group(u64::MAX) else {
            return 0;
        };
        self.cfg
            .cluster
            .iter()
            .enumerate()
            .skip(1)
            .take(req.cluster_cap as usize)
            .rev()
            .find(|(_, c)| {
                vote.level >= c.min_child
                    && c.timing.fits(now, vote.limits)
                    && (!c.notify || (available && req.mode != Mode::Quiescing))
            })
            .map_or(0, |(i, _)| i as u8)
    }
    /// Select a CPU level and publish its vote. Only the final voter can
    /// select a parent transition. Use the current transport status for
    /// the first check, then revalidate it at commit.
    /// linux: lpm_cpuidle_select, cluster_select and cluster_prepare.
    pub fn begin(
        &mut self,
        h: &(impl Clock + Diag + ?Sized),
        v: &impl Votes,
        w: &impl Wake,
        req: Request,
    ) -> Result<Plan> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let cpu = req.cpu;
        let group = self.index(cpu)?;
        let levels = self.cfg.groups[group].levels;
        let now = h.now();
        let level = levels
            .iter()
            .enumerate()
            .skip(1)
            .take(req.cpu_cap as usize)
            .rev()
            .find(|(_, l)| l.timing.fits(now, req.limits))
            .map_or(0, |(i, _)| i as u8);
        if !self.cpus.enter(
            cpu,
            Vote {
                level,
                limits: req.limits,
            },
        ) {
            return Err(Invalid::Cpu(cpu).into());
        }
        let cluster = self.parent(now, req, v.available() && w.ready());
        let plan = Plan {
            cpu,
            group,
            level,
            cluster,
            broadcast: req.mode != Mode::Suspend && levels[level as usize].broadcast,
            notify: self.cfg.cluster[cluster as usize].notify,
        };
        self.pending = Some(Pending {
            plan,
            mode: req.mode,
        });
        enter(h, &mut self.state, State::Voted);
        Ok(plan)
    }
    /// Drain the sleep context and install the architectural timer
    /// comparison. Retry a partial flush with another message budget.
    /// Retry an interrupted wake write or abort with [Self::exit].
    /// linux: system_sleep_enter, system_sleep_update_wakeup.
    pub async fn prepare_system(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        v: &mut impl Votes,
        w: &mut impl Wake,
        compare: Option<u64>,
        budget: usize,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Voted | State::Preparing | State::Prepared
        ) || !self.pending.is_some_and(|p| p.plan.notify)
        {
            return Err(Invalid::State.into());
        }
        // A refresh may carry an earlier compare. Retire the old
        // preparation even if a vote cannot be flushed this time.
        if self.state == State::Prepared {
            enter(h, &mut self.state, State::Preparing);
        }
        if (self.state == State::Voted && !w.ready())
            || !v.available()
            || v.flush(budget).map_err(bus)? != 0
        {
            return Err(Invalid::Busy.into());
        }
        if self.state == State::Voted {
            enter(h, &mut self.state, State::Preparing);
        }
        w.prepare(h, compare).await.map_err(bus)?;
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }

    /// linux: program_rimps_timer. A pending read acknowledges the old
    /// expiration. Even a disabled timer needs the clear-enable write.
    fn arm(&mut self, h: &(impl Barrier + ?Sized), now: Instant, p: Pending) -> Result<()> {
        let group = p.plan.group;
        let Some(m) = &self.regs[group] else {
            return Ok(());
        };
        let g = self.cfg.groups[group];
        if p.mode == Mode::Suspend
            || p.plan.level == 0
            || usize::from(p.plan.level) + 1 != g.levels.len()
        {
            return Ok(());
        }
        let Some(vote) = self.cpus.group(g.members) else {
            return Ok(());
        };
        if vote.level < p.plan.level || vote.limits.wake.is_none() {
            return Ok(());
        }
        let count = ticks(vote.limits.remaining_ns(now));
        if count == 0 {
            return Err(Invalid::Pending.into());
        }
        read(m, TIMER_PENDING)?;
        let ctrl = read(m, TIMER_CTRL)?;
        program(m, h, group, TIMER_CTRL, ctrl & !TIMER_CONTROL_EN)?;
        m.write(TIMER_VAL, count);
        // If the enable write reaches the timer but the readback fails,
        // exit must still disarm it before releasing the group's vote.
        self.armed[group] = true;
        program(m, h, group, TIMER_CTRL, ctrl | TIMER_CONTROL_EN)
    }
    /// Final synchronous transition. Pass a bit per CPU with a pending
    /// IPI or reschedule request. A failed commit retains the vote for
    /// [Self::exit]. Interrupts stay masked across the lock handoff.
    pub fn commit(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        cpu: usize,
        votes: &impl Votes,
        wake: &mut impl Wake,
        pending: u64,
    ) -> Result<Instruction> {
        let entry = self.pending.ok_or(Invalid::State)?;
        let plan = entry.plan;
        if plan.cpu != cpu
            || self.state
                != if plan.notify {
                    State::Prepared
                } else {
                    State::Voted
                }
        {
            return Err(Invalid::State.into());
        }
        let now = h.now();
        let vote = self.cpus.vote(cpu).ok_or(Invalid::Cpu(cpu))?;
        let level = self.cfg.groups[plan.group].levels[plan.level as usize];
        let involved = if plan.cluster == 0 {
            1 << cpu
        } else {
            self.online()
        };
        if pending & involved != 0
            || vote.limits.remaining_ns(now) == 0
            || (plan.level != 0 && !level.timing.fits(now, vote.limits))
        {
            return Err(Invalid::Pending.into());
        }
        let parent = if plan.cluster == 0 {
            None
        } else {
            let parent_mode = self.cfg.cluster[plan.cluster as usize];
            let common = self.cpus.group(u64::MAX).ok_or(Invalid::State)?;
            if !parent_mode.timing.fits(now, common.limits) || common.limits.remaining_ns(now) == 0
            {
                return Err(Invalid::Pending.into());
            }
            Some(parent_mode.id)
        };
        if plan.notify && (!votes.available() || votes.dirty()) {
            return Err(Invalid::Busy.into());
        }
        let instruction = if plan.level == 0 {
            Instruction::Wfi
        } else {
            Instruction::Suspend(
                self.cfg
                    .encoding
                    .power(level, parent)
                    .ok_or(Invalid::Levels)?,
            )
        };
        self.arm(h, now, entry)?;
        if plan.notify {
            wake.notify(h).map_err(bus)?;
        }
        self.pending = None;
        enter(
            h,
            &mut self.state,
            if plan.notify {
                State::Sleeping
            } else {
                State::Running
            },
        );
        Ok(instruction)
    }
    /// First wake disables the group timer and retrieves the wake
    /// interrupt snapshot once. A peer leaving during preparation
    /// invalidates the plan. The preparing CPU must then leave too.
    /// Retry a failed exit with the same CPU. Its vote remains live, but
    /// no new entry may commit until all returning CPUs have retired.
    /// linux: disable_rimps_timer, cluster_unprepare.
    pub fn exit<W: Wake>(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        cpu: usize,
        w: &mut W,
    ) -> Result<Option<W::Event>> {
        let group = self.index(cpu)?;
        if self.cpus.vote(cpu).is_none() {
            return Err(Invalid::Cpu(cpu).into());
        }
        // A wake invalidates the outstanding entry even when the first
        // access fails. A peer can still finish the shared wake transaction.
        self.retiring |= 1 << cpu;
        let wake = matches!(
            self.state,
            State::Preparing | State::Prepared | State::Sleeping | State::Waking
        );
        enter(
            h,
            &mut self.state,
            if wake {
                State::Waking
            } else {
                State::Interrupted
            },
        );
        if self.armed[group] {
            let m = self.regs[group].as_ref().ok_or(Invalid::State)?;
            let ctrl = read(m, TIMER_CTRL)?;
            program(m, h, group, TIMER_CTRL, ctrl & !TIMER_CONTROL_EN)?;
            self.armed[group] = false;
        }
        let event = if wake {
            Some(w.resume(h).map_err(bus)?)
        } else {
            None
        };
        self.cpus.exit(cpu).ok_or(Invalid::State)?;
        self.retiring &= !(1 << cpu);
        if self.pending.is_some_and(|p| p.plan.cpu == cpu) {
            self.pending = None;
        }
        enter(
            h,
            &mut self.state,
            if self.pending.is_some() || self.retiring != 0 {
                State::Interrupted
            } else {
                State::Running
            },
        );
        Ok(event)
    }
    /// Release timer banks after every voter has returned.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Running | State::Handoff) || self.idle() != 0 {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Handoff);
        for (i, m) in self.regs.iter().enumerate() {
            if let Some(m) = m {
                program(m, h, i, TIMER_THRESHOLD, self.saved[i])?;
            }
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}

#[cfg(kani)]
impl<'a, M: Mmio, const N: usize, const G: usize> Controller<'a, M, N, G> {
    /// The controller in any state that use can bring about, for a `cfg` that
    /// [`Self::new`] accepts.
    pub(crate) fn any(regs: [Option<M>; G], cfg: Config<'a, G>) -> Self {
        let mut c = Self {
            regs,
            cfg,
            saved: kani::any(),
            armed: kani::any(),
            retiring: kani::any(),
            cpus: Tracker::new(cfg.online).unwrap(),
            pending: None,
            state: State::Attached,
        };
        for cpu in 0..N {
            let wake: Option<u64> = kani::any();
            let limits = Limits {
                wake: wake.map(Instant::from_nanos),
                latency_us: kani::any(),
            };
            let level = kani::any();
            if kani::any() {
                kani::assume(c.cpus.enter(cpu, Vote { level, limits }));
            }
        }
        if kani::any() {
            let plan = Plan {
                cpu: kani::any(),
                group: kani::any(),
                level: kani::any(),
                cluster: kani::any(),
                broadcast: kani::any(),
                notify: kani::any(),
            };
            c.pending = Some(Pending {
                plan,
                mode: Mode::any(),
            });
        }
        c.state = match kani::any::<u8>() {
            0 => State::Attached,
            1 => State::Handoff,
            2 => State::Running,
            3 => State::Voted,
            4 => State::Preparing,
            5 => State::Prepared,
            6 => State::Sleeping,
            7 => State::Waking,
            8 => State::Interrupted,
            _ => State::Stopped,
        };
        kani::assume(c.coherent());
        c
    }
    /// What holds between any two calls. The proofs start from any such
    /// state and show that each call leaves one.
    pub(crate) fn coherent(&self) -> bool {
        let idle = self.idle();
        let all_idle = self.online() & !idle == 0;
        // Only a group that is idle as a whole has a running timer.
        for (i, g) in self.cfg.groups.iter().enumerate() {
            let voted = g.members & idle != 0 && g.members & self.online() & !idle == 0;
            if self.armed[i] && !(voted && self.regs[i].is_some()) {
                return false;
            }
        }
        // The plan is the vote of a waiting CPU, with levels that exist.
        if let Some(Pending { plan, .. }) = self.pending
            && !(self.index(plan.cpu) == Ok(plan.group)
                && self
                    .cpus
                    .vote(plan.cpu)
                    .is_some_and(|v| v.level == plan.level)
                && usize::from(plan.level) < self.cfg.groups[plan.group].levels.len()
                && usize::from(plan.cluster) < self.cfg.cluster.len()
                && plan.notify == self.cfg.cluster[usize::from(plan.cluster)].notify
                && (plan.cluster == 0 || self.state == State::Interrupted || all_idle))
        {
            return false;
        }
        let planned = self.pending.is_some();
        let notify = self.pending.is_some_and(|p| p.plan.notify);
        let returning = self.retiring != 0;
        self.retiring & !idle == 0
            && match self.state {
                State::Attached | State::Handoff | State::Stopped => {
                    idle == 0 && !planned && !returning
                }
                State::Running => !planned && !returning,
                State::Voted => planned && !returning,
                State::Preparing | State::Prepared => notify && !returning,
                State::Sleeping => !planned && !returning && idle != 0 && all_idle,
                State::Waking => returning,
                State::Interrupted => planned || returning,
            }
    }
    /// A wake that failed and has not been retried.
    pub(crate) fn returning(&self, cpu: usize) -> bool {
        self.retiring & (1 << cpu) != 0
    }
    /// The group's timer may be running.
    pub(crate) fn armed(&self, group: usize) -> bool {
        self.armed[group]
    }
    /// The plan that waits for its commit.
    pub(crate) fn plan(&self) -> Option<(Plan, Mode)> {
        self.pending.map(|p| (p.plan, p.mode))
    }
    /// What the CPU asked for.
    pub(crate) fn limits(&self, cpu: usize) -> Option<Limits> {
        self.cpus.vote(cpu).map(|v| v.limits)
    }
}

#[cfg(kani)]
impl Mode {
    pub(crate) fn any() -> Self {
        match kani::any::<u8>() {
            0 => Self::Idle,
            1 => Self::Quiescing,
            _ => Self::Suspend,
        }
    }
}
