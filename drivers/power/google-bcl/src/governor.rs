//! Current-limit worker and asynchronous clock ceiling updates.
//! linux: google_bcl_qos.c and google_bcl_core.c.
//!
//! Give each governor its own clock port. The kernel serializes updates
//! with the thermal and DVFS clients, owns interrupt rearming and acts
//! on a persistent OILO1 alarm. A loss of communication never clears a
//! warning. Only a fresh sample can withdraw a cap.
use crate::{Error, Invalid, Result, Warnings, Zone, error::clock, warning::COUNT};
use clock::{Ceiling, Provider};
use core::time::Duration;
use hw::{
    Diag, Sleep,
    time::{Instant, ms},
};

/// Duration of an asserted warning.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    /// First mitigation interval.
    Light,
    /// Second mitigation interval.
    Medium,
    /// Persistent assertion.
    Heavy,
}

/// Warning and recovery intervals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Period between live warning checks.
    pub poll: Duration,
    /// Minimum time to keep a latched warning active.
    pub hold: Duration,
    /// Time at each recovery frequency.
    pub ramp: Duration,
    /// Period between ODPM current checks.
    pub meter: Duration,
    /// Optional persistent battery overload deadline.
    pub overload: Option<Duration>,
}

impl Timeouts {
    /// Linux sampling and recovery defaults. The overload timer needs a platform policy.
    pub const LINUX: Self = Self {
        poll: ms(5),
        hold: Duration::ZERO,
        ramp: ms(30),
        meter: ms(50),
        overload: None,
    };
    fn valid(self) -> bool {
        !self.poll.is_zero()
            && !self.ramp.is_zero()
            && !self.meter.is_zero()
            && self.overload != Some(Duration::ZERO)
    }
}
/// Per-clock ceilings, in hertz.
pub type Limits<const N: usize> = [Ceiling; N];
/// Limits in [`Zone`] order followed by optional staged recovery.
pub struct Config<I, const N: usize> {
    /// Distinct clock provider IDs in limit-column order.
    pub clocks: [I; N],
    /// Per-event limits. Leave unrelated clocks unbounded.
    pub warnings: [Limits<N>; COUNT],
    /// Three progressively lighter recovery levels, followed by full release.
    pub ramp: Option<[Limits<N>; 3]>,
    /// Worker timing.
    pub timing: Timeouts,
}
impl<I: Copy + Eq, const N: usize> Config<I, N> {
    /// Empty mitigation table with no ramp.
    pub const fn new(clocks: [I; N], timing: Timeouts) -> Self {
        Self {
            clocks,
            warnings: [[Ceiling::Unbounded; N]; COUNT],
            ramp: None,
            timing,
        }
    }
    fn validate(&self) -> Result<()> {
        if N == 0
            || self
                .clocks
                .iter()
                .enumerate()
                .any(|(i, id)| self.clocks[..i].contains(id))
        {
            return Err(Error::Invalid(Invalid::Domain));
        }
        if !self.timing.valid() {
            return Err(Error::Invalid(Invalid::Timeouts));
        }
        if self.warnings.iter().flatten().any(|v| !v.valid()) {
            return Err(Error::Invalid(Invalid::Rate));
        }
        if let Some(ramp) = &self.ramp {
            for i in 0..N {
                let [a, b, c] = [ramp[0][i], ramp[1][i], ramp[2][i]];
                if !a.valid() || !b.valid() || !c.valid() || a.merge(b) != a || b.merge(c) != b {
                    return Err(Error::Invalid(Invalid::Rate));
                }
            }
        }
        Ok(())
    }
}
#[derive(Clone, Copy)]
struct Active {
    start: Instant,
    latest: Instant,
    check: Instant,
}

impl Active {
    /// Keep the original overload deadline across repeated edges and
    /// reject a sampled level taken before the last edge or observation.
    fn observe(&mut self, at: Instant) -> bool {
        if at < self.latest {
            return false;
        }
        self.latest = at;
        true
    }
}
struct Ramp {
    step: usize,
    until: Option<Instant>,
}
/// Stateful worker. No device access occurs in the event methods.
pub struct Governor<'a, I, const N: usize> {
    cfg: &'a Config<I, N>,
    live: [Option<Active>; COUNT],
    active: Warnings,
    ramp: Option<Ramp>,
    alarm: bool,
    applied: Limits<N>,
    dirty: [bool; N],
    stopping: bool,
}
impl<'a, I: Copy + Eq, const N: usize> Governor<'a, I, N> {
    /// Validate limits without applying clock votes.
    pub fn new(cfg: &'a Config<I, N>) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            live: [None; COUNT],
            active: Warnings::NONE,
            ramp: None,
            alarm: false,
            applied: [Ceiling::Unbounded; N],
            dirty: [false; N],
            stopping: false,
        })
    }
    /// Sources still throttling, including warnings in the hold interval.
    pub const fn active(&self) -> Warnings {
        self.active
    }
    /// Recovery stage, indexed from zero. None during active warnings or after release.
    pub const fn ramp(&self) -> Option<usize> {
        match self.ramp {
            Some(ref r) => Some(r.step),
            None => None,
        }
    }
    /// Duration class for an individual alert.
    pub fn severity(&self, now: Instant, z: Zone) -> Option<Severity> {
        let elapsed = now.since(self.live[z.index()]?.start);
        let poll = self.cfg.timing.poll;
        Some(if elapsed < poll {
            Severity::Light
        } else if elapsed < poll.saturating_mul(2) {
            Severity::Medium
        } else {
            Severity::Heavy
        })
    }
    /// Latch edges without restarting the overload deadline on a repeat IRQ.
    /// Follow promptly with [`Self::sync`].
    pub fn assert(&mut self, now: Instant, events: Warnings) -> Result<()> {
        if self.stopping {
            return Err(Error::Invalid(Invalid::State));
        }
        if events != Warnings::NONE {
            self.ramp = None;
        }
        for z in events.iter() {
            let event = self.live[z.index()].get_or_insert(Active {
                start: now,
                latest: now,
                check: now.saturating_add(self.cfg.timing.poll),
            });
            event.observe(now);
        }
        self.active = self.active.union(events);
        self.check_alarm(now);
        Ok(())
    }
    /// Update only the warnings with successfully sampled physical levels.
    /// Use the time the input was sampled. A low predating the most recent
    /// interrupt or observation on that line cannot release a ceiling.
    pub fn sample(&mut self, now: Instant, observed: Warnings, high: Warnings) -> Result<()> {
        if self.stopping {
            return Err(Error::Invalid(Invalid::State));
        }
        self.check_alarm(now);
        let before = self.active;
        let mut raised = Warnings::NONE;
        for z in observed.iter() {
            if let Some(event) = &mut self.live[z.index()] {
                if !event.observe(now) {
                    continue;
                }
                if !high.contains(z) && now.since(event.start) >= self.cfg.timing.hold {
                    self.live[z.index()] = None;
                    self.active = self.active.with(z, false);
                } else {
                    event.check = now.saturating_add(self.cfg.timing.poll);
                    if !high.contains(z) {
                        event.check = event
                            .check
                            .min(event.start.saturating_add(self.cfg.timing.hold));
                    }
                }
            } else if high.contains(z) {
                raised = raised.with(z, true);
            }
        }
        self.assert(now, raised)?;
        if self.active == Warnings::NONE && before != Warnings::NONE && self.cfg.ramp.is_some() {
            self.ramp = Some(Ramp {
                step: 0,
                until: None,
            });
        }
        Ok(())
    }
    /// Absolute overcurrent deadline. Run the timer even if the clock
    /// provider is busy. No automatic shutdown or policy override.
    pub fn overload_deadline(&self) -> Option<Instant> {
        Some(
            self.live[Zone::Oilo1.index()]?
                .start
                .saturating_add(self.cfg.timing.overload?),
        )
    }
    fn check_alarm(&mut self, now: Instant) {
        if self.overload_deadline().is_some_and(|at| now >= at) {
            self.alarm = true;
        }
    }
    /// Whether the overload safety deadline elapsed. Remains set until
    /// the host has handled the event and acknowledged it.
    pub const fn alarm(&self) -> bool {
        self.alarm
    }
    /// Clear the latch only after the overload source has deasserted.
    pub fn acknowledge(&mut self) -> Result<()> {
        if self.active.contains(Zone::Oilo1) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.alarm = false;
        Ok(())
    }
    /// Sources due for a new physical sample.
    pub fn due(&self, now: Instant) -> Warnings {
        let mut due = Warnings::NONE;
        for z in self.active.iter() {
            if self.live[z.index()].is_some_and(|a| now >= a.check) {
                due = due.with(z, true);
            }
        }
        due
    }
    /// Next timer wakeup, excluding immediately pending clock updates.
    pub fn next(&self) -> Option<Instant> {
        let poll = self.live.iter().flatten().map(|a| a.check).min();
        let ramp = self.ramp.as_ref().and_then(|r| r.until);
        let alarm = if self.alarm {
            None
        } else {
            self.overload_deadline()
        };
        poll.into_iter().chain(ramp).chain(alarm).min()
    }
    /// Advance at most one recovery stage. A stage starts timing only
    /// after the corresponding clock updates have completed.
    pub fn advance(&mut self, now: Instant) {
        self.check_alarm(now);
        if let Some(r) = &mut self.ramp
            && r.until.is_some_and(|t| now >= t)
        {
            if r.step == 2 {
                self.ramp = None;
            } else {
                r.step += 1;
                r.until = None;
            }
        }
    }

    fn target(&self, i: usize) -> Ceiling {
        if self.stopping {
            return Ceiling::Unbounded;
        }
        if let (Some(r), Some(levels)) = (&self.ramp, &self.cfg.ramp) {
            return levels[r.step][i];
        }
        self.active.iter().fold(Ceiling::Unbounded, |a, z| {
            a.merge(self.cfg.warnings[z.index()][i])
        })
    }
    /// Combined requested ceilings after all active constraints.
    pub fn desired(&self) -> Limits<N> {
        core::array::from_fn(|i| self.target(i))
    }
    /// Whether a clock update is required or the previous attempt is uncertain.
    pub fn pending(&self) -> bool {
        (0..N).any(|i| self.dirty[i] || self.target(i) != self.applied[i])
            || self.ramp.as_ref().is_some_and(|r| r.until.is_none())
    }
    /// Tighten before releasing. On error, recover the shared clock
    /// manager first and then retry this call. Reconciliation rewrites
    /// any uncertain vote even when the desired limit has changed back.
    pub async fn sync<
        B: ?Sized,
        P: Provider<B, Ceiling, Id = I> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        p: &mut P,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        for tighten in [true, false] {
            for (i, &id) in self.cfg.clocks.iter().enumerate() {
                let next = self.target(i);
                let prev = self.applied[i];
                if next == prev && !self.dirty[i] {
                    continue;
                }
                let reducing =
                    next != Ceiling::Unbounded && (self.dirty[i] || prev.merge(next) == next);
                if reducing != tighten {
                    continue;
                }
                self.dirty[i] = true;
                p.request(b, h, id, next).await.map_err(clock)?;
                self.applied[i] = next;
                self.dirty[i] = false;
            }
        }
        let now = h.now();
        self.check_alarm(now);
        if let Some(r) = &mut self.ramp {
            r.until
                .get_or_insert_with(|| now.saturating_add(self.cfg.timing.ramp));
        }
        Ok(())
    }
    /// After masking the sources and confirming deassertion, cancel any
    /// remaining ramp and withdraw all limits. Repeat after cancellation.
    pub async fn stop<
        B: ?Sized,
        P: Provider<B, Ceiling, Id = I> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        p: &mut P,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.active != Warnings::NONE {
            return Err(Error::Invalid(Invalid::State));
        }
        self.stopping = true;
        self.ramp = None;
        self.sync(p, b, h).await
    }
}
