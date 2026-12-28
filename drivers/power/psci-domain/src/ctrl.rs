//! Votes of the CPUs and the choice of states.
//! linux: cpuidle-psci.c, cpuidle-psci-domain.c and `cpu_power_down_ok()`
//! in drivers/pmdomain/governor.c.
use crate::{
    Fault, Idle, Invalid, Result, Topology,
    table::{MAX_DOMAINS, TOPOLOGY, power},
};
use cpuidle::{Limits, Tracker, Vote};
use hw::{Diag, Instant, error::BusError, lifecycle::enter};
use smccc::{
    Monitor,
    psci::{Entry, Format, Kind, PowerState, Suspend},
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Not started.
    Attached,
    /// CPUs may go idle.
    Running,
    /// No idle state in use.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Stopped => Stopped,
    }
}
/// How often a domain slept.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Usage {
    /// Accepted by the firmware.
    pub entered: u32,
    /// Refused, for example as another CPU had just woken up.
    pub rejected: u32,
}
/// What one CPU does now.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use]
pub struct Plan {
    cpu: usize,
    state: Option<PowerState>,
    domains: u8,
}
impl Plan {
    /// The CPU of this plan.
    pub const fn cpu(&self) -> usize {
        self.cpu
    }
    /// The state for the firmware, or `None` for a plain wait.
    pub const fn state(&self) -> Option<PowerState> {
        self.state
    }
    /// Mask of the domains that this CPU takes down as the last one.
    pub const fn domains(&self) -> u8 {
        self.domains
    }
    /// Sleep. `entry` is the resume address for a state that loses the
    /// context. `wfi` waits for an interrupt.
    pub fn run<M: Monitor + ?Sized>(
        &self,
        provider: &impl Suspend<M>,
        m: &mut M,
        entry: Option<Entry>,
        wfi: impl FnOnce(),
    ) -> Result<()> {
        let down = self.state.is_some_and(|s| s.kind == Kind::PowerDown);
        if entry.is_some() != down {
            return Err(Invalid::Entry.into());
        }
        match self.state {
            None => {
                wfi();
                Ok(())
            }
            Some(state) => provider
                .suspend(m, state, entry)
                .map_err(|e| match e.bus_kind() {
                    hw::Kind::Gone => crate::Error::Gone,
                    kind => Fault::Refused(kind).into(),
                }),
        }
    }
}
/// The idle votes of `N` CPUs.
pub struct Controller<const N: usize> {
    topology: Topology,
    state: State,
    format: Format,
    shared: bool,
    votes: Tracker<N>,
    down: u8,
    usage: [Usage; MAX_DOMAINS],
}
// Deepest state that pays off. linux: cpu_power_down_ok(). The time of the
// entry comes on top of the shortest useful time.
pub(crate) fn deepest(states: &[Idle], now: Instant, limits: Limits) -> Option<Idle> {
    let left = limits.remaining_ns(now);
    states.iter().rev().copied().find(|s| {
        let t = s.timing;
        t.exit_us <= limits.latency_us
            && left >= (u64::from(t.minimum_us) + u64::from(t.entry_us)) * 1000
    })
}
impl<const N: usize> Controller<N> {
    /// Check the topology. `online` is the mask of the running CPUs.
    pub fn new(topology: Topology, online: u64) -> Result<Self> {
        if !topology.valid(N) {
            return Err(TOPOLOGY);
        }
        let votes = Tracker::new(online).ok_or(TOPOLOGY)?;
        Ok(Self {
            topology,
            state: State::Attached,
            format: Format::Extended,
            shared: false,
            votes,
            down: 0,
            usage: [Usage::default(); MAX_DOMAINS],
        })
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Mask of the domains that sleep, or are about to.
    pub const fn down(&self) -> u8 {
        self.down
    }
    /// Counters of a domain.
    pub fn usage(&self, domain: usize) -> Option<Usage> {
        self.usage.get(domain).copied()
    }
    /// Allow idle states. `shared` says that the firmware is in OS
    /// initiated mode, which the domain states need.
    pub fn start(&mut self, h: &(impl Diag + ?Sized), format: Format, shared: bool) -> Result<()> {
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        self.topology.encodable(format)?;
        self.format = format;
        self.shared = shared;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    // The state for domain `i` when nobody in it is awake.
    fn sleep(&self, i: usize, now: Instant) -> Option<Idle> {
        let domain = self.topology.domains.get(i)?;
        let vote = self.votes.group(domain.cpus)?;
        let children = self.topology.domains.iter().enumerate();
        let ready = children
            .filter(|(_, d)| d.parent.map(usize::from) == Some(i))
            .all(|(j, d)| self.down & (1 << j) != 0 || d.cpus & self.votes.online() == 0);
        if vote.level == 0 || !ready {
            return None;
        }
        deepest(domain.states, now, vote.limits)
    }
    /// The CPU goes idle until `limits.wake` at the latest. When it is the
    /// last one of its domains, those go down too.
    pub fn enter(&mut self, cpu: usize, now: Instant, limits: Limits) -> Result<Plan> {
        self.running()?;
        let states = *self.topology.cpus.get(cpu).ok_or(Invalid::Cpu(cpu))?;
        let own = states.iter().rev().find(|s| s.timing.fits(now, limits));
        // Domains follow only the deepest state of a CPU.
        let deep = own.is_some() && own == states.last();
        let vote = Vote {
            level: u8::from(deep),
            limits,
        };
        if !self.votes.enter(cpu, vote) {
            return Err(Invalid::Cpu(cpu).into());
        }
        let mut param = own.map(|s| s.param);
        let mut domains = 0;
        let mut at = if self.shared && deep {
            self.topology.leaf(cpu)
        } else {
            None
        };
        while let Some(i) = at {
            let Some(state) = self.sleep(i, now) else {
                break;
            };
            param = Some(state.param);
            domains |= 1 << i;
            self.down |= 1 << i;
            at = self.topology.domains[i].parent.map(usize::from);
        }
        // Checked for every state at the start.
        let state = param.map(|p| power(self.format, p)).transpose()?;
        Ok(Plan {
            cpu,
            state,
            domains,
        })
    }
    /// The CPU is awake again. `slept` is false when [`Plan::run`] failed.
    /// Returns the mask of the domains that this CPU brings back as the
    /// first one.
    pub fn exit(&mut self, plan: Plan, slept: bool) -> Result<u8> {
        self.running()?;
        if self.votes.exit(plan.cpu).is_none() {
            return Err(Invalid::Cpu(plan.cpu).into());
        }
        let mut up = 0;
        for (i, (d, usage)) in (self.topology.domains.iter())
            .zip(&mut self.usage)
            .enumerate()
        {
            if plan.domains & (1 << i) != 0 {
                let n = if slept {
                    &mut usage.entered
                } else {
                    &mut usage.rejected
                };
                *n = n.wrapping_add(1);
            }
            if d.cpus >> plan.cpu & 1 != 0 {
                up |= self.down & (1 << i);
            }
        }
        self.down &= !up;
        Ok(up)
    }
    /// Take a CPU in or out. Call it on that CPU, or before it starts. A
    /// domain whose last running CPU leaves stays up until the next CPU in
    /// it goes idle.
    pub fn set_online(&mut self, cpu: usize, online: bool) -> Result<()> {
        let bad = Invalid::Cpu(cpu);
        let bit = cpuidle::bit(cpu).filter(|_| cpu < N).ok_or(bad)?;
        let mask = if online {
            self.votes.online() | bit
        } else {
            self.votes.online() & !bit
        };
        if self.votes.set_online(mask) {
            Ok(())
        } else {
            Err(bad.into())
        }
    }
    /// No more idle states. All CPUs have to be awake.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.running()?;
        if self.votes.idle() != 0 {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
