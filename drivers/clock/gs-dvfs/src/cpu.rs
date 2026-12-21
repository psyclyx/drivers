//! ACME CPU cluster changes. Linux exynos-acme.c.
//!
//! One writer per clock and cluster. Bring up the idle controller before
//! taking a required hold. Mark the cluster online after bringing the
//! first CPU up, and offline before turning off the last CPU. Ignore
//! frozen hotplug callbacks while suspended.
//!
//! Supply the actual monitored CPU mask for each operation. Scale only
//! after all required TMU zones are active. If a write is interrupted,
//! keep the same idle provider and restore the prior rate before
//! attempting further transitions.
use crate::{
    Controller, Invalid, Result,
    clocks::{maximum, minimum},
    opp::Table,
};
use clock::{Ceiling, Demand, Provider};
use cpuidle::exynos::Hold;
use hw::{Diag, Sleep, lifecycle::enter};
use ipc::Rpc;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Domain selected.
    Attached,
    /// Reading current frequency.
    Starting,
    /// Available to the CPU governor.
    Online,
    /// Held at the lowest operating point.
    Offline,
    /// Frozen at the resume rate.
    Suspended,
    /// Released to firmware.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Online => Running,
        Offline => Stopped,
        Suspended => Stopped,
        Stopped => Stopped,
    }
}
/// Per-cluster requirements.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Nonempty sibling CPU mask in the host idle topology.
    pub cpus: u64,
    /// Prevent cluster power down during rate changes.
    pub need_awake: bool,
    /// Require the full sibling mask to be thermally monitored.
    pub require_tmu: bool,
    /// Override the calibration resume frequency in kHz.
    pub resume: Option<u32>,
}

/// Resources shared with other clusters and thermal consumers.
pub struct Services<'b, B: ?Sized, I: ?Sized> {
    /// ACPM DVFS channel.
    pub bus: &'b mut B,
    /// Idle interlock. The unit provider rejects required holds.
    pub idle: &'b mut I,
    /// Logical CPUs covered by active TMU zones.
    pub monitored: u64,
}

/// Governor range in kHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Minimum QoS rate.
    pub minimum: u32,
    /// Maximum including skin temperature limits.
    pub maximum: u32,
}

impl Policy {
    /// All calibrated levels.
    pub const OPEN: Self = Self {
        minimum: 0,
        maximum: u32::MAX,
    };
    /// Resolve an inclusive window, rounding the floor up and cap down.
    pub fn verified(self, table: &Table<'_>) -> Result<Self> {
        if self.minimum > self.maximum {
            return Err(Invalid::Frequency.into());
        }
        let top = table.down(self.maximum).khz;
        let low = table.up(self.minimum).khz.min(top);
        Ok(Self {
            minimum: low,
            maximum: top,
        })
    }
}

/// One serialized change. The host owns governor timing and policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    /// CPU frequency table index, in ascending order.
    Target(u8),
    /// QoS limits, including the skin temperature governor.
    Policy(Policy),
    /// Full ECT cooling index from the junction temperature monitor.
    Junction(Option<u32>),
    /// Last CPU leaving or first CPU arriving.
    Online(bool),
    /// AP suspend or resume.
    Suspend(bool),
    /// Shared clock minimum.
    Demand(Demand),
    /// Shared power or thermal cap.
    Ceiling(Ceiling),
}

/// Last acknowledged CPU frequency policy in kHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Governor target before clamping.
    pub target: u32,
    /// Requested rate with all applicable constraints.
    pub rate: u32,
    /// Smaller of the junction and skin caps for scheduler pressure.
    pub thermal: u32,
    /// Effective QoS floor.
    pub minimum: u32,
    /// Effective ceiling including other vote sources.
    pub maximum: u32,
}

#[derive(Clone, Copy)]
struct Votes {
    target: u32,
    policy: Policy,
    floor: u32,
    cap: u32,
    junction: u32,
}
impl Votes {
    fn status(self, table: &Table<'_>, mode: State, resume: Option<u32>) -> Status {
        let thermal = self.junction.min(self.policy.maximum);
        let max = thermal.min(self.cap);
        let (minimum, maximum) = match mode {
            State::Offline => (table.lowest().khz, table.lowest().khz),
            State::Suspended => {
                let frozen = table.resume(resume).khz.min(max);
                (frozen, frozen)
            }
            _ => (self.policy.minimum.max(self.floor).min(max), max),
        };
        let rate = self.target.clamp(minimum, maximum);
        Status {
            target: self.target,
            rate,
            thermal,
            minimum,
            maximum,
        }
    }
}

/// ACME owns one synchronous firmware clock, its CPU target, and both
/// sources of thermal pressure. The firmware can further cap the clock.
pub struct Cluster<'a> {
    ctrl: Controller<'a>,
    table: Table<'a>,
    cfg: Config,
    votes: Votes,
    state: State,
    applied: Option<u32>,
    pending: bool,
}
impl<'a> Cluster<'a> {
    /// Bind an exclusive DVFS domain without contacting firmware.
    pub fn new(table: Table<'a>, cfg: Config) -> Result<Self> {
        if cfg.cpus == 0 || cfg.resume == Some(0) {
            return Err(Invalid::Domain.into());
        }
        let policy = Policy::OPEN.verified(&table)?;
        let votes = Votes {
            target: table.boot().khz,
            policy,
            floor: 0,
            cap: u32::MAX,
            junction: policy.maximum,
        };
        Ok(Self {
            ctrl: Controller::new(table.domain(), false),
            table,
            cfg,
            votes,
            state: State::Attached,
            applied: None,
            pending: false,
        })
    }
    /// ACPM domain ID.
    pub const fn id(&self) -> u8 {
        self.table.domain().id()
    }
    /// Current CPU PM mode.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Immutable CPU requirements.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// A rate write must be reconciled with the same idle provider.
    pub const fn pending(&self) -> bool {
        self.pending
    }
    /// Committed policy. During recovery this is the rate to restore.
    pub fn status(&self) -> Option<Status> {
        if matches!(
            self.state,
            State::Online | State::Suspended | State::Offline
        ) {
            Some(self.votes.status(&self.table, self.state, self.cfg.resume))
        } else {
            None
        }
    }
    fn hold(&self, idle: &mut (impl Hold + ?Sized)) -> Result<()> {
        if self.cfg.need_awake && !idle.hold(self.cfg.cpus) {
            return Err(Invalid::Awake.into());
        }
        Ok(())
    }
    fn release(&self, idle: &mut (impl Hold + ?Sized)) {
        if self.cfg.need_awake {
            idle.release(self.cfg.cpus);
        }
    }
    /// Read the observed firmware frequency. A gated or out-of-range
    /// value selects the boot fallback for the initial policy. Retry
    /// this call after an interrupted handoff.
    pub async fn start<B: Rpc<4> + ?Sized, I: Hold + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        s: &mut Services<'_, B, I>,
        h: &H,
    ) -> Result<u32> {
        if !matches!(
            self.state,
            State::Attached | State::Starting | State::Stopped
        ) {
            return Err(Invalid::State.into());
        }
        self.hold(s.idle)?;
        enter(h, &mut self.state, State::Starting);
        let result = self.ctrl.start(s.bus, h).await;
        self.release(s.idle);
        let running = result?;
        let target = self
            .table
            .points()
            .find(|p| p.khz == running)
            .unwrap_or_else(|| self.table.boot());
        let policy = Policy::OPEN.verified(&self.table)?;
        self.votes = Votes {
            target: target.khz,
            policy,
            floor: 0,
            cap: u32::MAX,
            junction: policy.maximum,
        };
        self.applied = Some(running);
        enter(h, &mut self.state, State::Online);
        Ok(running)
    }

    fn plan(&self, change: Change) -> Result<(Votes, State)> {
        let mut mode = self.state;
        let mut next = self.votes;
        match change {
            Change::Target(index) if mode == State::Online => {
                next.target = self.table.cpu(index)?.khz;
            }
            Change::Policy(policy) => next.policy = policy.verified(&self.table)?,
            Change::Junction(index) => {
                next.junction = index
                    .map_or_else(|| self.table.highest(), |n| self.table.junction(n))
                    .khz;
            }
            Change::Online(on) if mode != State::Suspended => {
                mode = if on { State::Online } else { State::Offline }
            }
            Change::Suspend(on) if mode != State::Offline => {
                mode = if on { State::Suspended } else { State::Online }
            }
            Change::Demand(demand) => {
                let floor = minimum(demand)?;
                if floor > self.table.highest().khz {
                    return Err(Invalid::Frequency.into());
                }
                next.floor = self.table.up(floor).khz;
            }
            Change::Ceiling(cap) => {
                let limit = maximum(cap)?;
                if limit < self.table.lowest().khz {
                    return Err(Invalid::Frequency.into());
                }
                next.cap = self.table.down(limit).khz;
            }
            _ => return Err(Invalid::State.into()),
        }
        Ok((next, mode))
    }

    async fn write<B: Rpc<4> + ?Sized, I: Hold + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        s: &mut Services<'_, B, I>,
        h: &H,
        khz: u32,
    ) -> Result<()> {
        if self.cfg.require_tmu && self.cfg.cpus & !s.monitored != 0 {
            return Err(Invalid::Thermal.into());
        }
        self.hold(s.idle)?;
        self.pending = true;
        self.ctrl.set_rate(s.bus, h, khz).await?;
        self.applied = Some(khz);
        self.pending = false;
        self.release(s.idle);
        Ok(())
    }
    /// Compute the complete target before the first firmware access.
    /// Commit votes only after the corresponding write succeeds.
    pub async fn apply<B: Rpc<4> + ?Sized, I: Hold + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        s: &mut Services<'_, B, I>,
        h: &H,
        change: Change,
    ) -> Result<Status> {
        if self.pending || self.status().is_none() {
            return Err(Invalid::State.into());
        }
        let (votes, mode) = self.plan(change)?;
        let status = votes.status(&self.table, mode, self.cfg.resume);
        if self.applied != Some(status.rate) || mode == State::Online && self.state != State::Online
        {
            self.write(s, h, status.rate).await?;
        }
        self.votes = votes;
        if mode != self.state {
            enter(h, &mut self.state, mode);
        }
        Ok(status)
    }
    /// Retry the last accepted rate under the same PM interlock after
    /// restoring the transport. A failed retry keeps the interlock.
    pub async fn restore<B: Rpc<4> + ?Sized, I: Hold + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        s: &mut Services<'_, B, I>,
        h: &H,
    ) -> Result<()> {
        if self.pending {
            let rate = self.status().ok_or(Invalid::State)?.rate;
            self.write(s, h, rate).await?;
        }
        Ok(())
    }
    /// Stop without changing the rate. Release all clients first.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.pending || self.state == State::Starting {
            return Err(Invalid::State.into());
        }
        self.ctrl.stop(h)?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}

/// Shared vote entry point for a set of independent CPU domains.
pub struct Clusters<'c, 'a>(&'c mut [Cluster<'a>]);
impl<'c, 'a> Clusters<'c, 'a> {
    /// Reject duplicate domains and overlapping CPU ownership.
    pub fn new(clusters: &'c mut [Cluster<'a>]) -> Result<Self> {
        for (i, c) in clusters.iter().enumerate() {
            if clusters[..i]
                .iter()
                .any(|p| p.id() == c.id() || p.cfg.cpus & c.cfg.cpus != 0)
            {
                return Err(Invalid::Domain.into());
            }
        }
        Ok(Self(clusters))
    }
    async fn vote<B: Rpc<4> + ?Sized, I: Hold + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        s: &mut Services<'_, B, I>,
        h: &H,
        id: u8,
        change: Change,
    ) -> Result<()> {
        let c = self
            .0
            .iter_mut()
            .find(|c| c.id() == id)
            .ok_or(Invalid::Domain)?;
        c.restore(s, h).await?;
        c.apply(s, h, change).await.map(|_| ())
    }
}
impl<B: Rpc<4> + ?Sized, I: Hold + ?Sized> Provider<Services<'_, B, I>, Demand>
    for Clusters<'_, '_>
{
    type Id = u8;
    type Error = crate::Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        s: &mut Services<'_, B, I>,
        h: &H,
        id: u8,
        value: Demand,
    ) -> Result<()> {
        self.vote(s, h, id, Change::Demand(value)).await
    }
}
impl<B: Rpc<4> + ?Sized, I: Hold + ?Sized> Provider<Services<'_, B, I>, Ceiling>
    for Clusters<'_, '_>
{
    type Id = u8;
    type Error = crate::Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        s: &mut Services<'_, B, I>,
        h: &H,
        id: u8,
        value: Ceiling,
    ) -> Result<()> {
        self.vote(s, h, id, Change::Ceiling(value)).await
    }
}

/// Share a single ACPM endpoint between CPU and device providers.
/// Bind each firmware ID once. CPU clusters and the remaining domains
/// can now participate in the same clock manager and cooling votes.
pub struct Combined<'p, 'c, 'a, P: ?Sized> {
    /// CPU domains.
    pub cpus: &'p mut Clusters<'c, 'a>,
    /// Remaining clock domains, for example the DSU and BCI.
    pub devices: &'p mut P,
}
impl<'c, 'a, 's, B, I, P, V> Provider<Services<'s, B, I>, V> for Combined<'_, 'c, 'a, P>
where
    B: Rpc<4> + ?Sized,
    I: Hold + ?Sized,
    P: Provider<B, V, Id = u8, Error = crate::Error> + ?Sized,
    V: clock::Request,
    Clusters<'c, 'a>: Provider<Services<'s, B, I>, V, Id = u8, Error = crate::Error>,
{
    type Id = u8;
    type Error = crate::Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        s: &mut Services<'s, B, I>,
        h: &H,
        id: u8,
        value: V,
    ) -> Result<()> {
        if self.cpus.0.iter().any(|c| c.id() == id) {
            self.cpus.request(s, h, id, value).await
        } else {
            self.devices.request(s.bus, h, id, value).await
        }
    }
}
