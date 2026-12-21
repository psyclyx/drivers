//! Linux exynos-cpupm.c C2, cluster power-down and system idle.
//!
//! Serialize [Controller] with PMU access and hotplug under one domain
//! lock. Mask interrupts, quiesce outstanding work, enter broadcast mode,
//! and collect deadlines in the host. Pass a system mask only after ACPM
//! has flushed, the SICD notifiers have allowed entry and a final check
//! for pending work. Drop the lock for [Entry::run]. On return, reacquire
//! the lock and call [Controller::exit] even after a failed suspend.
use crate::{
    Banks, Cpu, Error, Hint, Invalid, Mode, Result, SleepState, System, Timeouts, Unsupported,
    error::access,
    regs::{CANCEL_FLAG, CPU_STATE, PMU_IDLE_IP},
};
use cpuidle::{
    Limits, Timing, Tracker, Vote, bit,
    exynos::{Route, Wake},
    mask,
};
use hw::{Barrier, Clock, Diag, Fence, Instant, Mmio, lifecycle::enter};
use smccc::{
    Monitor,
    psci::{self, Format, Kind, PowerState, Suspend},
};
use syscon::Syscon;
/// C2 registration for one logical CPU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slot {
    /// Hardware status and power hint fields.
    pub cpu: Cpu,
    /// Original-format PSCI suspend state.
    pub power: PowerState,
    /// CPU timing and minimum residency.
    pub timing: Timing,
}

/// A shared cluster power mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cluster {
    /// All sibling CPUs including offline slots.
    pub members: u64,
    /// CPUs permitted to initiate collapse.
    pub allowed: u64,
    /// Domain timing and target residency.
    pub timing: Timing,
}

/// System idle eligibility.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sicd {
    /// CPUs allowed to enter system idle.
    pub allowed: u64,
    /// Shared timing requirements.
    pub timing: Timing,
    /// Bit per external PMU_IDLE_IP indicator to check.
    pub external: u8,
    /// Wake source words for system idle.
    pub enables: [u32; 2],
}

/// Power topology and initial online state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<const N: usize, const G: usize> {
    /// Per-CPU hardware assignments.
    pub slots: [Slot; N],
    /// Disjoint sibling groups.
    pub clusters: [Cluster; G],
    /// Optional system idle.
    pub system: Option<Sicd>,
    /// Initially active logical CPUs.
    pub online: u64,
    /// Boot CPU, whose cluster can remain powered during SICD.
    pub boot: usize,
}

/// CPU idle decision and external interlocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request<T> {
    /// Logical CPU making the request.
    pub cpu: usize,
    /// Earliest wake time and latency ceiling.
    pub limits: Limits,
    /// Local cluster transition permitted.
    pub cluster: bool,
    /// External wake mask if system idle is permitted.
    pub system: Option<T>,
}

/// Unlocked suspend request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// Entering CPU.
    pub cpu: usize,
    /// State passed to PSCI.
    pub power: PowerState,
    /// Entering the last CPU of a powered cluster.
    pub cluster: bool,
    /// SICD entered.
    pub system: bool,
}

impl Entry {
    /// The host supplies the resume trampoline after saving CPU state.
    pub fn run<M: Monitor + ?Sized>(
        self,
        provider: &impl Suspend<M>,
        monitor: &mut M,
        resume: psci::Entry,
    ) -> Result<()> {
        if provider.format() != Some(Format::Original) {
            return Err(Unsupported::Format.into());
        }
        provider
            .suspend(monitor, self.power, Some(resume))
            .map_err(access)
    }
}
/// First-wake and cancellation decisions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Outcome {
    /// Firmware cancelled entry or the host aborted.
    pub cancelled: bool,
    /// First return from this cluster.
    pub cluster: bool,
    /// First return from system idle.
    pub system: bool,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No CPU hints owned.
    Attached,
    /// Available for entries, withdrawals and hotplug.
    Running,
    /// Programming hints and wake sources, exit to unwind on failure.
    Changing,
    /// CPU domain in SICD, the first returning CPU restores it.
    Sleeping,
    /// Interrupted return, retry exit for the same CPU.
    Returning,
    /// No CPUs left idle.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Changing => Configured,
        Sleeping => Running,
        Returning => Handoff,
        Stopped => Stopped,
    }
}
/// One power domain. The caller maps NSCODE separately from PMU_ALIVE.
pub struct Controller<M, const N: usize, const G: usize> {
    page: M,
    cfg: Config<N, G>,
    votes: Tracker<N>,
    collapsed: u64,
    held: u64,
    busy: u64,
    system: System<'static>,
    pending: Option<usize>,
    returning: Option<Outcome>,
    state: State,
}
pub(crate) fn timely<const N: usize>(
    votes: &Tracker<N>,
    now: Instant,
    members: u64,
    timing: Timing,
) -> bool {
    votes
        .group(members)
        .is_some_and(|v| v.limits.remaining_ns(now) != 0 && timing.fits(now, v.limits))
}

impl<M: Mmio, const N: usize, const G: usize> Controller<M, N, G> {
    /// Validate all slot assignments and PSCI modes. No MMIO access.
    pub fn new(page: M, cfg: Config<N, G>) -> Result<Self> {
        let votes = Tracker::new(cfg.online).ok_or(Invalid::Topology)?;
        let valid = mask(N).ok_or(Invalid::Topology)?;
        if N > 9 || G > 3 || cfg.boot >= N || cfg.system.is_some_and(|s| s.allowed & !valid != 0) {
            return Err(Invalid::Topology.into());
        }
        let mut assigned = 0;
        for group in cfg.clusters {
            if group.members == 0
                || group.members & assigned != 0
                || group.allowed & !group.members != 0
            {
                return Err(Invalid::Topology.into());
            }
            assigned |= group.members;
        }
        if valid != assigned {
            return Err(Invalid::Topology.into());
        }
        for (i, slot) in cfg.slots.iter().enumerate() {
            if !slot.cpu.valid()
                || cfg.slots[..i].iter().any(|prev| {
                    prev.cpu.status == slot.cpu.status || prev.cpu.inform == slot.cpu.inform
                })
            {
                return Err(Invalid::Topology.into());
            }
            if slot.power.kind != Kind::PowerDown || slot.power.encode(Format::Original).is_none() {
                return Err(Unsupported::Format.into());
            }
        }
        Ok(Self {
            page,
            cfg,
            votes,
            collapsed: 0,
            held: 0,
            busy: 0,
            system: System::new(Mode::Sicd, &mut [], Timeouts::LINUX)?,
            pending: None,
            returning: None,
            state: State::Attached,
        })
    }
    /// Current transition.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Logical CPU mask.
    #[must_use]
    pub const fn online(&self) -> u64 {
        self.votes.online()
    }
    /// Processors in C2 or deeper.
    #[must_use]
    pub const fn idle(&self) -> u64 {
        self.votes.idle()
    }
    /// CPU owning a failed or interrupted transition. Recover with exit.
    #[must_use]
    pub const fn pending(&self) -> Option<usize> {
        self.pending
    }
    /// Read the NSCODE cancellation flag after firmware return.
    pub fn cancelled(&self, cpu: usize) -> Result<bool> {
        if cpu >= N {
            return Err(Invalid::Cpu(cpu).into());
        }
        match self.page.read(CPU_STATE.at(cpu, 4)) {
            u32::MAX => Err(Error::Gone),
            value => Ok(value & CANCEL_FLAG != 0),
        }
    }
    /// Enable idle and clear boot-time hints on online CPUs.
    pub fn start(&mut self, p: &mut impl Syscon, h: &impl Diag) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        for (i, slot) in self.cfg.slots.iter().enumerate() {
            if self.online() & (1 << i) != 0 {
                slot.cpu.set(p, Hint::C1)?;
            }
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    fn group(&self, cpu: usize) -> Result<Cluster> {
        let member = bit(cpu).ok_or(Invalid::Cpu(cpu))?;
        self.cfg
            .clusters
            .iter()
            .copied()
            .find(|c| c.members & member != 0)
            .ok_or(Invalid::Cpu(cpu).into())
    }
    /// Publish the final hotplug hint at the CPU boundary. The host
    /// performs PSCI CPU_ON or CPU_OFF separately and serializes entry.
    /// linux: cpuhp_cpupm_online and cpuhp_cpupm_offline.
    pub fn hotplug(&mut self, p: &mut impl Syscon, cpu: usize, online: bool) -> Result<()> {
        let cluster = self.group(cpu)?;
        let flag = 1 << cpu;
        if self.state != State::Running || cluster.members & (self.idle() | self.held) != 0 {
            return Err(Invalid::Busy.into());
        }
        if (self.online() & flag != 0) == online {
            return Ok(());
        }
        let hint = if online {
            Hint::C1
        } else if self.online() & cluster.members == flag {
            Hint::Cluster
        } else {
            Hint::C2
        };
        self.cfg.slots[cpu].cpu.set(p, hint)?;
        if !self.votes.set_online(self.online() ^ flag) {
            return Err(Invalid::Topology.into());
        }
        Ok(())
    }
    /// Logical CPUs protected against cluster collapse by clock changes.
    #[must_use]
    pub const fn held(&self) -> u64 {
        self.held
    }

    /// Publish the caller's aggregated busy mask for internal IPs.
    /// Wake the domain before new work if SICD is already committed.
    pub fn set_busy(&mut self, mask: u64) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::Busy.into());
        }
        self.busy = mask;
        Ok(())
    }
    fn eligible(
        &self,
        now: Instant,
        p: &impl Syscon,
        flag: u64,
        members: u64,
        timing: Timing,
    ) -> Result<bool> {
        if !timely(&self.votes, now, members, timing) {
            return Ok(false);
        }
        let mut peers = members & self.online() & !flag;
        while peers != 0 {
            let i = peers.trailing_zeros() as usize;
            if self.cfg.slots[i].cpu.detecting(p)? {
                return Ok(false);
            }
            peers &= peers - 1;
        }
        Ok(true)
    }
    fn allow_system(&self, now: Instant, p: &impl Syscon, flag: u64, s: Sicd) -> Result<bool> {
        if self.held != 0 || self.busy != 0 || s.allowed & flag == 0 {
            return Ok(false);
        }
        let boot_cluster = self.group(self.cfg.boot)?;
        if self.online() & !(self.collapsed | boot_cluster.members) != 0 {
            return Ok(false);
        }
        if !self.eligible(now, p, flag, self.online(), s.timing)? {
            return Ok(false);
        }
        for i in 0..8 {
            if s.external & (1 << i) != 0 && p.status(PMU_IDLE_IP.at(i, 4)).map_err(access)? == 0 {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Publish the CPU vote and any eligible parent modes. A short idle
    /// opportunity returns `None` for local WFI. On error, unwind any
    /// [pending](Self::pending) CPU with [Self::exit] before retrying.
    /// linux: exynos_cpupm_enter, entry_allow, enter_power_mode.
    pub fn prepare<P: Syscon + Wake>(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &mut P,
        h: &(impl Clock + Barrier + Diag),
        req: Request<P::Mask>,
    ) -> Result<Option<Entry>> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let cpu = req.cpu;
        let cluster = self.group(cpu)?;
        let flag = 1 << cpu;
        let slot = self.cfg.slots[cpu];
        if (self.online() & !self.idle()) & flag == 0 {
            return Err(Invalid::Cpu(cpu).into());
        }
        let now = h.now();
        if !slot.timing.fits(now, req.limits) || req.limits.remaining_ns(now) == 0 {
            return Ok(None);
        }
        if !self.votes.enter(
            cpu,
            Vote {
                level: 1,
                limits: req.limits,
            },
        ) {
            return Err(Invalid::Cpu(cpu).into());
        }
        self.pending = Some(cpu);
        enter(h, &mut self.state, State::Changing);
        slot.cpu.set(p, Hint::C2)?;
        let collapse = req.cluster
            && self.held & cluster.members == 0
            && cluster.allowed & flag != 0
            && self.eligible(now, p, flag, cluster.members, cluster.timing)?;
        if collapse {
            slot.cpu.set(p, Hint::Cluster)?;
            self.collapsed |= cluster.members;
        }
        let mut system_timing = None;
        if let Some((cfg, wake)) = self.cfg.system.zip(req.system)
            && self.allow_system(h.now(), p, flag, cfg)?
        {
            slot.cpu.set(p, Hint::Sicd)?;
            self.system.prepare(b, p, h)?;
            p.arm(wake, Route::Sicd(cfg.enables)).map_err(access)?;
            system_timing = Some(cfg.timing);
        }
        h.fence(Fence::Full);
        // Protected writes and wake setup consume time. Recheck each
        // selected level against its earliest voter before releasing the lock.
        let now = h.now();
        if !timely(&self.votes, now, flag, slot.timing)
            || collapse && !timely(&self.votes, now, cluster.members, cluster.timing)
            || system_timing.is_some_and(|t| !timely(&self.votes, now, self.online(), t))
        {
            self.exit(b, p, h, cpu, true)?;
            return Ok(None);
        }
        let system = system_timing.is_some();
        self.pending = None;
        enter(
            h,
            &mut self.state,
            if system {
                State::Sleeping
            } else {
                State::Running
            },
        );
        Ok(Some(Entry {
            cpu,
            power: slot.power,
            cluster: collapse,
            system,
        }))
    }
    /// Withdraw one vote and restore shared state on first wake.
    /// Supply `aborted` if the host did not execute CPU_SUSPEND or
    /// firmware returned an error. A failed return retains its outcome
    /// for a retry without consuming another status report.
    /// linux: exynos_cpupm_exit, exynos_cpu_pm_notify_callback.
    pub fn exit(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &mut impl Syscon,
        h: &(impl Barrier + Diag),
        cpu: usize,
        aborted: bool,
    ) -> Result<Outcome> {
        if self.votes.vote(cpu).is_none() || self.pending.is_some_and(|n| n != cpu) {
            return Err(Invalid::Cpu(cpu).into());
        }
        let cluster = self.group(cpu)?;
        let outcome = if let Some(outcome) = self.returning {
            outcome
        } else {
            let failed = self.state == State::Changing;
            // This CPU is awake. Block further votes even if sampling
            // its firmware cancellation flag fails.
            if self.state != State::Returning {
                self.pending = Some(cpu);
                enter(h, &mut self.state, State::Returning);
            }
            let outcome = Outcome {
                cancelled: failed || aborted || self.cancelled(cpu)?,
                cluster: self.collapsed & cluster.members != 0,
                system: self.system.state() != SleepState::Running,
            };
            self.returning = Some(outcome);
            outcome
        };
        // Clear the returning core's hint, even if a different sibling
        // originally requested cluster collapse.
        self.cfg.slots[cpu].cpu.set(p, Hint::C1)?;
        if outcome.system && self.system.state() != SleepState::Running {
            self.system.resume_idle(b, p, h, outcome.cancelled)?;
        }
        h.fence(Fence::Full);
        self.collapsed &= !cluster.members;
        self.votes.exit(cpu).ok_or(Invalid::Cpu(cpu))?;
        self.pending = None;
        self.returning = None;
        enter(h, &mut self.state, State::Running);
        Ok(outcome)
    }
    /// Quiesce CPU PM before reboot or system suspend. Wake any
    /// outstanding voters first.
    pub fn stop(&mut self, h: &impl Diag) -> Result<()> {
        if self.state != State::Running || self.idle() != 0 || self.held != 0 {
            return Err(Invalid::Busy.into());
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}

impl<M: Mmio, const N: usize, const G: usize> cpuidle::exynos::Hold for Controller<M, N, G> {
    fn hold(&mut self, members: u64) -> bool {
        if self.state != State::Running
            || members & self.collapsed != 0
            || members & self.online() == 0
            || !self.cfg.clusters.iter().any(|c| c.members == members)
        {
            return false;
        }
        self.held |= members;
        true
    }
    fn release(&mut self, members: u64) {
        if self.cfg.clusters.iter().any(|c| c.members == members) {
            self.held &= !members;
        }
    }
}
