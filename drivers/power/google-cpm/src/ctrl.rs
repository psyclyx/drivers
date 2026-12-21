//! Eligibility, source discovery and alarm ownership.
use crate::{
    Config, Goal, Intent, Invalid,
    Reason::{
        Conditions, Converting, Detached, Disabled, Discovery, Finished, Fixed, Limited, Paused,
        Stale, Tapered, Temperature, Thermal, Unavailable,
    },
    Request, Result,
    limits::{Drive, alarm},
    throttle::{Countdown, Warnings},
};
use charger::{Envelope, Input, Pack, Phase, Point, Route};
use hw::{Diag, Instant, lifecycle::enter};

/// Lifecycle of a single protected charge path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No inherited route has been touched.
    Attached,
    /// No load enabled.
    Idle,
    /// The primary buck supplies the system, with or without charging.
    Buck,
    /// Direct charging with a confirmed source.
    Direct,
    /// Orderly reduction under active supervision.
    Reducing,
    /// End of charge, awaiting a fresh authorization or detach.
    Complete,
    /// An operation is in flight or interrupted.
    Changing,
    /// Recover the components and verify physical isolation.
    Failed,
    /// Both loads disabled, no return to fixed supply pending.
    Stopped,
}
hw::staged! { State{
    Attached=>Attached,Idle=>Configured,Buck=>Running,Direct=>Running,
    Reducing=>Running,Complete=>Configured,Changing=>Handoff,
    Failed=>Failed,Stopped=>Stopped
}}
impl State {
    pub(crate) const fn ready(self) -> bool {
        matches!(
            self,
            Self::Idle | Self::Buck | Self::Direct | Self::Reducing | Self::Complete
        )
    }
}
/// Result of the last charge selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    /// No attached input.
    Detached,
    /// Host withheld charging permission or requested shutdown.
    Disabled,
    /// Fixed input retained with the charge path disabled.
    Paused,
    /// No fresh gauge sample.
    Stale,
    /// Pack outside the charge temperature window.
    Temperature,
    /// No load permitted at the current cooling level.
    Thermal,
    /// No programmable path authorized for this source.
    Fixed,
    /// Charge demand or pack conditions prohibit direct charging.
    Conditions,
    /// Waiting on source discovery at the primary charger.
    Discovery,
    /// No adapter qualified before the discovery deadline.
    Unavailable,
    /// Selected converter or primary path cannot draw within limits.
    Limited,
    /// Verified conversion.
    Converting,
    /// Returning to the primary charger after a taper.
    Tapered,
    /// Reducing the load with a live source.
    Releasing,
    /// Direct converter completed charge.
    Finished,
}
/// Last acknowledged output and alarm work for the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use]
pub struct Update {
    /// Resulting state.
    pub state: State,
    /// Main charger and isolator command.
    pub route: Route,
    /// Last confirmed variable supply, otherwise absent.
    pub point: Option<Point>,
    /// Last converter regulation phase.
    pub phase: Option<Phase>,
    /// Selection reason.
    pub reason: Reason,
    /// Earliest controller alarm. Continue servicing provider IRQs and deadlines.
    pub next: Option<Instant>,
}
#[derive(Clone, Copy)]
pub(crate) struct Active {
    pub drive: Drive,
    pub point: Point,
    pub due: Instant,
    pub phase: Phase,
}
#[derive(Clone, Copy)]
pub(crate) struct Target {
    pub pack: Pack,
    pub goal: Goal,
    pub running: bool,
}
pub(crate) struct Plan {
    pub route: Route,
    pub reason: Reason,
    pub target: Option<Target>,
    pub expires: Option<Instant>,
}
impl Plan {
    pub(crate) const fn off(reason: Reason) -> Self {
        Self {
            route: Route::Off,
            reason,
            target: None,
            expires: None,
        }
    }
}
/// State for one primary charger and one direct converter. It is safe
/// to borrow the individual devices for event handling between calls.
#[must_use]
pub struct Controller<'a> {
    pub(crate) cfg: Config<'a>,
    pub(crate) state: State,
    pub(crate) route: Route,
    pub(crate) active: Option<Active>,
    pub(crate) armed: bool,
    pub(crate) drain: Option<Instant>,
    pub(crate) complete: Option<Input>,
    pub(crate) level: u32,
    pub(crate) acknowledged: u32,
    next: Option<Instant>,
    source: Option<Input>,
    held: bool,
    discovery: Option<Instant>,
    warnings: Warnings,
    taper: Countdown,
}
impl<'a> Controller<'a> {
    /// Validate profiles, limits and timers without bus I/O.
    pub fn new(cfg: Config<'a>) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            state: State::Attached,
            route: Route::Off,
            active: None,
            armed: false,
            drain: None,
            complete: None,
            level: 0,
            acknowledged: 0,
            next: None,
            source: None,
            held: false,
            discovery: None,
            warnings: Warnings::default(),
            taper: Countdown::default(),
        })
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Outstanding source obligation, retained across cancellation.
    /// The point is the previously agreed fixed fallback.
    pub const fn pending(&self) -> Option<(Input, Point)> {
        if let Some(a) = self.active {
            Some((a.drive.envelope.input, a.drive.fixed))
        } else {
            None
        }
    }
    /// Requested thermal level. An interrupted thermal change is
    /// retained and applied on the next successful service call.
    pub const fn level(&self) -> u32 {
        self.level
    }
    /// Current reduction in microamps following COP warnings.
    pub const fn backoff_ua(&self) -> u32 {
        self.warnings.offset
    }
    /// Earliest controller alarm since the last observation.
    pub const fn next(&self) -> Option<Instant> {
        self.next
    }
    /// Release the completion latch after host authorization. Schedule
    /// a fresh service call after any release.
    pub fn recharge(&mut self) -> Result<()> {
        if !self.state.ready() {
            return Err(Invalid::State.into());
        }
        self.complete = None;
        Ok(())
    }
    /// Bind a fresh sample and host charge demand for a cooling change.
    pub fn cooler(&mut self, request: Request) -> Cooler<'_, 'a> {
        Cooler {
            controller: self,
            request,
        }
    }
    pub(crate) fn begin(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Changing);
        self.next = None;
    }
    pub(crate) fn idle(&mut self, h: &(impl Diag + ?Sized), route: Route) {
        self.route = route;
        self.armed = false;
        self.active = None;
        self.drain = None;
        self.next = None;
        self.reset(None);
        enter(h, &mut self.state, State::Idle);
    }
    fn reset(&mut self, input: Option<Input>) {
        self.source = input;
        self.discovery = None;
        self.held = false;
        self.taper = Countdown::default();
        self.warnings = Warnings::default();
    }
    fn schedule(&mut self, deadline: Instant) {
        self.next = Some(self.next.map_or(deadline, |n| n.min(deadline)));
    }
    /// Report latched overcurrent warnings. Service the returned deadline,
    /// including an immediate service if the offset just changed.
    pub fn warn(&mut self, now: Instant, edges: u32) -> Result<Option<Instant>> {
        if !self.state.ready() {
            return Err(Invalid::State.into());
        }
        if let Some(rule) = self.cfg.backoff {
            let old = self.warnings.offset;
            self.warnings.record(now, edges, rule)?;
            if old != self.warnings.offset {
                self.schedule(now);
            }
            if let Some(t) = self.warnings.next {
                self.schedule(t);
            }
        }
        Ok(self.next)
    }
    // linux: gcpm_chg_select_logic. Discovery has its own deadline.
    // Keep using the verified fixed source until a binding is supplied.
    pub(crate) fn assess(
        &mut self,
        now: Instant,
        r: Request,
        choice: Option<(Input, Goal)>,
    ) -> Result<Plan> {
        if self.complete.is_some_and(|i| r.goal(i).is_none()) {
            self.complete = None;
        }
        let Some((input, mut goal)) = choice else {
            self.reset(None);
            return Ok(Plan::off(Detached));
        };
        if self.source != Some(input) {
            self.reset(Some(input));
        }
        if let Some(rule) = self.cfg.backoff {
            self.warnings.advance(now, rule)?;
        }
        if self.complete.is_some() {
            return Ok(Plan::off(Finished));
        }
        goal.validate()?;
        if goal.charge_ua == 0 && r.intent != Intent::Hold {
            return Ok(Plan::off(Disabled));
        }
        let cap = self.cfg.cap(self.level, input);
        if cap.blocked() {
            self.held = true;
            return Ok(Plan::off(Thermal));
        }
        let Some(reading) = r.reading else {
            return Ok(Plan::off(Stale));
        };
        if reading.at > now || now.since(reading.at) >= self.cfg.max_age {
            return Ok(Plan::off(Stale));
        }
        let pack = reading.pack;
        if !(self.cfg.cold_mc..self.cfg.hot_mc).contains(&pack.temperature_mc) {
            return Ok(Plan::off(Temperature));
        }
        let expires = alarm(reading.at, self.cfg.max_age)?;
        goal.charge_ua = goal.charge_ua.saturating_sub(self.warnings.offset);
        let profile = self.cfg.profile(input);
        if r.intent == Intent::Hold {
            return Ok(profile
                .system(input, goal, cap)
                .map_or(Plan::off(Limited), |route| Plan {
                    route,
                    reason: Paused,
                    target: None,
                    expires: Some(expires),
                }));
        }
        let load = profile.conventional(goal, cap);
        let mut plan = Plan {
            route: load.map_or(Route::Off, |l| Route::Charge(input, l)),
            reason: if load.is_some() { Fixed } else { Limited },
            target: None,
            expires: Some(expires),
        };
        let Some(program) = goal.program else {
            return Ok(plan);
        };
        let running = self.active.is_some_and(|a| a.drive.envelope.input == input);
        if r.intent == Intent::Taper {
            let next = if let Some(t) = self.cfg.taper.filter(|_| running) {
                self.taper.sample(now, t, pack, goal)?
            } else {
                None
            };
            let Some(target) = next else {
                plan.reason = Tapered;
                return Ok(plan);
            };
            goal = target;
        } else if r.intent != Intent::Release {
            self.taper = Countdown::default();
        }
        let threshold = profile.direct;
        let ua = goal.charge_ua.min(cap.direct_ua).min(
            program
                .input_ua
                .min(cap.input_ua)
                .min(program.limits.max_ua)
                .saturating_mul(program.ratio as u32),
        );
        if ua <= threshold.hold_ua && running {
            self.held = true;
        }
        if ua >= threshold.resume_ua {
            self.held = false;
        }
        let desired = Point {
            uv: goal.float_uv,
            ua,
        };
        if threshold.eligible(pack, desired, running, self.held) {
            plan.target = Some(Target {
                pack,
                goal,
                running,
            });
        } else {
            plan.reason = Conditions;
        }
        Ok(plan)
    }
    pub(crate) fn decide(
        &mut self,
        now: Instant,
        p: &mut Plan,
        env: Option<Envelope>,
    ) -> Result<Option<Drive>> {
        let Some(t) = p.target else {
            self.discovery = None;
            return Ok(None);
        };
        let input = self.source.ok_or(Invalid::State)?;
        if !t.running {
            let deadline = match self.discovery {
                Some(d) => d,
                None => alarm(now, self.cfg.timeouts.discovery(input))?,
            };
            if now >= deadline || env.is_none() {
                self.discovery = Some(deadline);
                p.reason = if now >= deadline {
                    Unavailable
                } else {
                    Discovery
                };
                return Ok(None);
            }
        }
        self.discovery = None;
        let e = env.ok_or(crate::Fault::Contract)?;
        if e.input != input {
            return Err(crate::Fault::Contract.into());
        }
        let Some(d) = Drive::select(e, t.goal, self.cfg.cap(self.level, input)) else {
            p.reason = Limited;
            return Ok(None);
        };
        let keep = self.active.is_some_and(|a| a.drive == d);
        let desired = Point {
            uv: d.float_uv,
            ua: d.capacity(t.pack.voltage_uv).unwrap_or(0),
        };
        if !self
            .cfg
            .profile(input)
            .direct
            .eligible(t.pack, desired, keep, self.held)
        {
            p.reason = Limited;
            return Ok(None);
        }
        p.reason = Converting;
        Ok(Some(d))
    }
    pub(crate) fn publish(
        &mut self,
        h: &(impl Diag + ?Sized),
        now: Instant,
        p: &Plan,
    ) -> Result<Update> {
        let state = if let Some(a) = self.active {
            self.schedule(a.due);
            if let Some(deadline) = self.drain {
                self.schedule(deadline);
                State::Reducing
            } else {
                State::Direct
            }
        } else if matches!(self.route, Route::Charge(..) | Route::System { .. }) {
            State::Buck
        } else if self.complete.is_some() {
            State::Complete
        } else {
            State::Idle
        };
        if matches!(state, State::Buck | State::Direct | State::Reducing) {
            let expiry = p.expires.ok_or(Invalid::State)?;
            if now >= expiry {
                return Err(crate::Fault::Expired.into());
            }
            self.schedule(expiry);
            self.schedule(alarm(now, self.cfg.timeouts.heartbeat)?);
        }
        if let Some(deadline) = self.discovery.filter(|t| *t > now) {
            self.schedule(deadline);
        }
        if let Some(deadline) = self.warnings.next {
            self.schedule(deadline);
        }
        if let Some(deadline) = self.taper.next.filter(|_| self.active.is_some()) {
            self.schedule(deadline);
        }
        self.acknowledged = self.level;
        enter(h, &mut self.state, state);
        Ok(Update {
            state,
            route: self.route,
            point: self.active.map(|a| a.point),
            phase: self.active.map(|a| a.phase),
            reason: p.reason,
            next: self.next,
        })
    }
}
/// Thermal binding for a fresh observation. Use [`thermal::Cooling`]
/// with the [`crate::Hardware`] as the bus. Acknowledgement requires a
/// successful application of the corresponding charger limits.
pub struct Cooler<'a, 'c> {
    pub(crate) controller: &'a mut Controller<'c>,
    pub(crate) request: Request,
}

impl Cooler<'_, '_> {
    /// Critical state after all intermediate mitigation levels.
    pub const fn maximum(&self) -> u32 {
        self.controller.cfg.cooling.len() as u32 + 1
    }
    /// Last level acknowledged through a successful path operation.
    pub const fn current(&self) -> u32 {
        self.controller.acknowledged
    }
}
