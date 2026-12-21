//! Per-CPU sampling, hotplug and idle caching.
//! linux: arm-memlat-mon.c update_counts, memlat_idle_read_events,
//! gs_perf_mon.c gs_perf_mon_tick_update_counters, gs_perf_mon_update_clients.
use crate::{Decrease, Events, Invalid, Result, Sample, error::counter, sample::N};
use hw::{Clock, Diag, Instant, lifecycle::enter};
use perf::{Counters, Group};
/// Counter selection and polling interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Pinned fields.
    pub events: Events,
    /// Scheduler ticks between reads, at least one.
    pub ticks: u32,
    /// Fallback sample age in microseconds, zero disables.
    pub timeout_us: u64,
    /// Counter rollback policy.
    pub decrease: Decrease,
}

impl Config {
    /// Sample on every scheduled tick with no additional timeout.
    #[must_use]
    pub const fn periodic(events: Events) -> Self {
        Self {
            events,
            ticks: 1,
            timeout_us: 0,
            decrease: Decrease::Wrap,
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Counter selection bound.
    Attached,
    /// Opening events and obtaining a baseline.
    Starting,
    /// Counters accessible on the owning CPU.
    Running,
    /// Reading cached totals only.
    Idle,
    /// Releasing handles.
    Stopping,
    /// No live handles.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Idle => Running,
        Stopping => Handoff,
        Stopped => Stopped,
    }
}
/// One CPU. Use one controller per admitted CPU and share the completed
/// sample with any number of governors. The group stays pinned in idle.
pub struct Controller<I> {
    cfg: Config,
    state: State,
    group: Group<I, N>,
    previous: [u64; N],
    cached: [u64; N],
    last: Option<Sample>,
    baseline: Instant,
    idle: u8,
    ticks: u32,
}
impl<I: Copy + Eq> Controller<I> {
    /// Bind events without touching the counter provider.
    pub fn new(cfg: Config) -> Self {
        Self {
            cfg,
            state: State::Attached,
            group: Group::new(cfg.events.group()),
            previous: [0; N],
            cached: [0; N],
            last: None,
            baseline: Instant::from_nanos(0),
            idle: 0,
            ticks: 0,
        }
    }
    /// Current polling state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Read-only event configuration.
    #[must_use]
    pub const fn config(&self) -> Config {
        self.cfg
    }
    fn capture(&self, c: &mut (impl Counters<Id = I> + ?Sized)) -> Result<[u64; N]> {
        self.group
            .sample(c)
            .map_err(counter)?
            .ok_or(Invalid::State.into())
    }
    fn reset(&mut self, raw: [u64; N], now: Instant) {
        self.baseline = now;
        self.previous = raw;
        self.ticks = 0;
        self.last = None;
    }
    /// Pin missing events. Partial opens are reusable on retry and
    /// releasable by [Self::stop]. No data before a complete baseline.
    pub fn start(
        &mut self,
        c: &mut (impl Counters<Id = I> + ?Sized),
        h: &(impl Clock + Diag + ?Sized),
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Starting | State::Stopped
        ) {
            return Err(Invalid::State.into());
        }
        if self.cfg.ticks == 0
            || self.cfg.events.access.is_some() != self.cfg.events.writeback.is_some()
        {
            return Err(Invalid::Config.into());
        }
        enter(h, &mut self.state, State::Starting);
        self.group.start(c).map_err(counter)?;
        let raw = self.capture(c)?;
        self.reset(raw, h.now());
        self.idle = 0;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Snapshot for governor use. Idle depth follows notifications even
    /// when the sample period is longer than an idle interval.
    #[must_use]
    #[inline]
    pub fn latest(&self) -> Option<Sample> {
        if !matches!(self.state, State::Running | State::Idle) {
            return None;
        }
        self.last.map(|s| Sample {
            idle: self.idle,
            ..s
        })
    }
    /// Scheduler tick. Return a new interval only when due.
    #[inline]
    pub fn tick(
        &mut self,
        c: &mut (impl Counters<Id = I> + ?Sized),
        now: Instant,
    ) -> Result<Option<Sample>> {
        self.update(c, now, false)
    }
    /// Measure now regardless of tick count. Sub-microsecond intervals
    /// leave the baseline in place and return no data.
    #[inline]
    pub fn poll(
        &mut self,
        c: &mut (impl Counters<Id = I> + ?Sized),
        now: Instant,
    ) -> Result<Option<Sample>> {
        self.update(c, now, true)
    }
    #[inline]
    fn update(
        &mut self,
        c: &mut (impl Counters<Id = I> + ?Sized),
        now: Instant,
        force: bool,
    ) -> Result<Option<Sample>> {
        if !matches!(self.state, State::Running | State::Idle) {
            return Err(Invalid::State.into());
        }
        let elapsed_us = elapsed(now, self.baseline)?;
        if !force {
            self.ticks = self.ticks.saturating_add(1);
        }
        if elapsed_us == 0
            || !force
                && self.ticks < self.cfg.ticks
                && (self.cfg.timeout_us == 0 || elapsed_us <= self.cfg.timeout_us)
        {
            return Ok(None);
        }
        let raw = if self.state == State::Idle {
            self.cached
        } else {
            self.capture(c)?
        };
        let change = core::array::from_fn(|i| self.cfg.decrease.delta(raw[i], self.previous[i]));
        let sample = Sample {
            end: now,
            elapsed_us,
            delta: self.cfg.events.decode(change),
            idle: self.idle,
        };
        self.baseline = now;
        self.previous = raw;
        self.last = Some(sample);
        self.ticks = 0;
        Ok(Some(sample))
    }
    /// Save totals before the CPU powers down. Further polls use
    /// only the saved snapshot. A deeper idle entry updates the depth.
    pub fn idle(
        &mut self,
        c: &mut (impl Counters<Id = I> + ?Sized),
        h: &(impl Diag + ?Sized),
        depth: u8,
    ) -> Result<()> {
        if depth == 0 {
            return Err(Invalid::Depth.into());
        }
        match self.state {
            State::Running => {
                self.cached = self.capture(c)?;
                enter(h, &mut self.state, State::Idle);
            }
            State::Idle => {}
            _ => return Err(Invalid::State.into()),
        }
        self.idle = depth;
        Ok(())
    }
    /// Resume on the owning CPU. Rebaseline if any counter lost state.
    pub fn wake(
        &mut self,
        c: &mut (impl Counters<Id = I> + ?Sized),
        h: &(impl Clock + Diag + ?Sized),
        lost: bool,
    ) -> Result<()> {
        if self.state != State::Idle {
            return Err(Invalid::State.into());
        }
        if lost {
            let raw = self.capture(c)?;
            self.reset(raw, h.now());
        }
        self.idle = 0;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Release events in reverse order, including after failed handoff.
    /// Counter access must be restored first.
    pub fn stop(
        &mut self,
        c: &mut (impl Counters<Id = I> + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<()> {
        if self.state == State::Stopped {
            return Ok(());
        }
        enter(h, &mut self.state, State::Stopping);
        self.group.stop(c).map_err(counter)?;
        self.last = None;
        self.idle = 0;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
fn elapsed(now: Instant, prior: Instant) -> Result<u64> {
    Ok(now
        .as_nanos()
        .checked_sub(prior.as_nanos())
        .ok_or(Invalid::Timestamp)?
        / 1000)
}
/// Client update cadence. Call from a regular worker and use [Self::overdue]
/// from a scheduler tick to decide whether to wake the backup worker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cadence {
    last: Instant,
    interval_us: u64,
    backup_us: u64,
}
impl Cadence {
    /// Zero backup disables backup wakeups. The normal interval is nonzero.
    pub fn new(now: Instant, interval_us: u64, backup_us: u64) -> Result<Self> {
        if interval_us == 0 || backup_us != 0 && backup_us < interval_us {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            last: now,
            interval_us,
            backup_us,
        })
    }
    /// Time since the last admitted update exceeded the backup interval.
    #[inline]
    pub fn overdue(&self, now: Instant) -> Result<bool> {
        Ok(self.backup_us != 0 && elapsed(now, self.last)? > self.backup_us)
    }
    /// Admit at most one client update per period.
    #[inline]
    pub fn admit(&mut self, now: Instant) -> Result<bool> {
        let due = elapsed(now, self.last)? >= self.interval_us;
        if due {
            self.last = now;
        }
        Ok(due)
    }
}
