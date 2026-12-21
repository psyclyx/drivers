//! Physical handoffs and cancellation recovery.
//! linux: gcpm_dc_start, gcpm_dc_stop, gcpm_pps_work and
//! gcpm_pps_wlc_dc_work.
use crate::{
    Controller, Cooler, Error, Fault, Intent, Invalid, Reason, Request, Result, State, Update,
    ctrl::{Active, Plan},
    limits::{Drive, alarm},
};
use charger::{Buck, Envelope, Input, Mode, Phase, Point, Pump, Route, Source};
use hw::{Diag, Instant, Kind, Sleep, error::BusError, lifecycle::enter};
use thermal::Cooling;

/// Physical observation by the host after a failed or cancelled change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// No source reprogramming was attempted.
    Unchanged,
    /// The indicated input was physically disconnected.
    Detached(Input),
    /// An independent contract or receiver check verified this fallback.
    Fixed(Input, Point),
}
impl Recovery {
    pub(crate) fn accepts(self, pending: Option<(Input, Point)>) -> bool {
        match (self, pending) {
            (Self::Unchanged, None) => true,
            (Self::Detached(i), Some((j, _))) => i == j,
            (Self::Fixed(i, p), Some((j, q))) => i == j && p == q,
            _ => false,
        }
    }
}
fn provider(e: impl BusError, which: fn(Kind) -> Fault) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        kind => which(kind).into(),
    }
}
fn primary(e: impl BusError) -> Error {
    provider(e, Fault::Primary)
}
fn pump(e: impl BusError) -> Error {
    provider(e, Fault::Converter)
}
fn supply(e: impl BusError) -> Error {
    provider(e, Fault::Supply)
}
fn verify(got: Point, expected: Point) -> Result<()> {
    if got != expected {
        return Err(Fault::Contract.into());
    }
    Ok(())
}
fn valid(now: Instant, expires: Instant) -> Result<()> {
    if now >= expires {
        return Err(Fault::Expired.into());
    }
    Ok(())
}
pub(crate) fn reduction(window: Envelope, from: Point, to: Point) -> bool {
    window.allows(to) && to.uv <= from.uv && to.ua <= from.ua && to != from
}
/// One short borrow of the charging hardware. A missing programmable
/// source leaves discovery on the fixed supply. Keep a binding available
/// throughout a live programmable session, including the return to fixed
/// mode. Use [`Self::single`] when only one adapter is needed.
pub struct Hardware<'a, B: ?Sized, M: ?Sized, P: ?Sized, U: ?Sized, W: ?Sized> {
    /// Shared bus or host context for projected buses.
    pub bus: &'a mut B,
    /// Main charger and isolation switches.
    pub primary: &'a mut M,
    /// Direct converter.
    pub pump: &'a mut P,
    /// Wired programmable source after PD discovery.
    pub usb: Option<&'a mut U>,
    /// Wireless source after authorization and calibration.
    pub wireless: Option<&'a mut W>,
}
impl<'a, B: ?Sized, M: ?Sized, P: ?Sized, S: ?Sized> Hardware<'a, B, M, P, S, S> {
    /// Bind one source. Use `None` while discovery is in progress.
    pub fn single(
        bus: &'a mut B,
        primary: &'a mut M,
        pump: &'a mut P,
        input: Input,
        source: Option<&'a mut S>,
    ) -> Self {
        let (usb, wireless) = match input {
            Input::Usb => (source, None),
            Input::Wireless => (None, source),
        };
        Self {
            bus,
            primary,
            pump,
            usb,
            wireless,
        }
    }
}
impl<
    B: ?Sized,
    M: Buck<B> + ?Sized,
    P: Pump<B> + ?Sized,
    U: Source<B> + ?Sized,
    W: Source<B> + ?Sized,
> Hardware<'_, B, M, P, U, W>
{
    fn envelope(&self, input: Input) -> Result<Option<Envelope>> {
        match input {
            Input::Usb => self
                .usb
                .as_deref()
                .map(Source::envelope)
                .transpose()
                .map_err(supply),
            Input::Wireless => self
                .wireless
                .as_deref()
                .map(Source::envelope)
                .transpose()
                .map_err(supply),
        }
    }
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        i: Input,
        mode: Mode,
        p: Point,
    ) -> Result<()> {
        let actual = match i {
            Input::Usb => self
                .usb
                .as_deref_mut()
                .ok_or(Fault::Contract)?
                .set(self.bus, h, mode)
                .await
                .map_err(supply)?,
            Input::Wireless => self
                .wireless
                .as_deref_mut()
                .ok_or(Fault::Contract)?
                .set(self.bus, h, mode)
                .await
                .map_err(supply)?,
        };
        verify(actual, p)
    }
    async fn inspect<H: Sleep + Diag + ?Sized>(&mut self, h: &H, a: Active) -> Result<()> {
        let actual = match a.drive.envelope.input {
            Input::Usb => self
                .usb
                .as_deref_mut()
                .ok_or(Fault::Contract)?
                .check(self.bus, h)
                .await
                .map_err(supply)?,
            Input::Wireless => self
                .wireless
                .as_deref_mut()
                .ok_or(Fault::Contract)?
                .check(self.bus, h)
                .await
                .map_err(supply)?,
        };
        verify(actual, a.point)
    }
    async fn route<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
        r: Route,
    ) -> Result<()> {
        self.primary.route(self.bus, h, r).await.map_err(primary)?;
        c.route = r;
        Ok(())
    }
    /// Adopt a verified idle converter. Isolate both loads and
    /// optionally retain the indicated supply for discovery.
    pub async fn start<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
        keep: Option<Input>,
    ) -> Result<()> {
        if !matches!(c.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        c.begin(h);
        let route = keep.map_or(Route::Off, Route::Isolate);
        if let Err(e) = self.route(c, h, route).await {
            return Err(self.fail(c, h, e).await);
        }
        c.idle(h, route);
        Ok(())
    }
    async fn disable<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
    ) -> Result<()> {
        if c.armed {
            self.pump.stop(self.bus, h).await.map_err(pump)?;
            c.armed = false;
        }
        Ok(())
    }
    // The primary and converter may be physically independent. Attempt
    // the primary cutoff even if the converter is no longer responding.
    async fn isolate<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
    ) -> Result<()> {
        let converter = self.disable(c, h).await;
        let primary = self.route(c, h, Route::Off).await;
        if primary == Err(Error::Gone) {
            return primary;
        }
        converter.and(primary)
    }
    async fn fail<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
        e: Error,
    ) -> Error {
        let result = self.isolate(c, h).await;
        enter(h, &mut c.state, State::Failed);
        if e == Error::Gone {
            e
        } else {
            result.err().unwrap_or(e)
        }
    }
    /// Immediate emergency cutoff without adapter negotiation or ramp.
    /// Remain failed until recovery. Retry if either path could still
    /// be active. The caller owns any external isolation on bus loss.
    pub async fn cutoff<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
    ) -> Result<()> {
        c.begin(h);
        let result = self.isolate(c, h).await;
        enter(h, &mut c.state, State::Failed);
        result
    }
    /// Recover an interrupted transaction. Quiesce first, then consume
    /// a physical observation matching [`Controller::pending`].
    pub async fn recover<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
        recovery: Recovery,
    ) -> Result<()> {
        self.cutoff(c, h).await?;
        if !recovery.accepts(c.pending()) {
            return Err(Invalid::State.into());
        }
        c.idle(h, Route::Off);
        Ok(())
    }
    // Stop switching before opening the direct path. Keep receiver
    // power while restoring the approved fixed point. A disconnected
    // input can be relinquished without any attempted negotiation.
    async fn leave<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
        present: bool,
    ) -> Result<()> {
        self.disable(c, h).await?;
        if let Some((i, fixed)) = c.pending() {
            if present {
                self.route(c, h, Route::Isolate(i)).await?;
                self.set(h, i, Mode::Fixed, fixed).await?;
            } else {
                self.route(c, h, Route::Off).await?;
            }
            c.active = None;
        }
        c.drain = None;
        Ok(())
    }
    async fn program<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        e: Envelope,
        p: Point,
    ) -> Result<()> {
        if !e.allows(p) {
            return Err(Fault::Limits.into());
        }
        self.set(h, e.input, Mode::Programmable(p), p).await
    }
    // Record shutdown obligations before yielding to either provider.
    async fn enable<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
        drive: Drive,
        plan: &Plan,
    ) -> Result<()> {
        let expires = plan
            .expires
            .ok_or(Invalid::State)?
            .min(alarm(h.now(), c.cfg.timeouts.handoff)?);
        let cycle = drive.cycle(plan.target.ok_or(Invalid::State)?.pack.voltage_uv);
        let envelope = drive.envelope;
        self.route(c, h, Route::Isolate(envelope.input)).await?;
        c.armed = true;
        let point = self
            .pump
            .prepare(self.bus, h, envelope, cycle)
            .await
            .map_err(pump)?;
        valid(h.now(), expires)?;
        if !envelope.allows(point) {
            return Err(Fault::Limits.into());
        }
        c.active = Some(Active {
            drive,
            point,
            due: expires,
            phase: Phase::Ramp,
        });
        self.program(h, envelope, point).await?;
        valid(h.now(), expires)?;
        self.route(c, h, drive.route()).await?;
        valid(h.now(), expires)?;
        self.pump.enable(self.bus, h, point).await.map_err(pump)?;
        valid(h.now(), expires)?;
        c.active.as_mut().ok_or(Invalid::State)?.due = alarm(h.now(), c.cfg.timeouts.start)?;
        Ok(())
    }
    async fn feedback<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
        plan: &mut Plan,
        mut active: Active,
    ) -> Result<()> {
        self.primary.check(self.bus, h).await.map_err(primary)?;
        self.inspect(h, active).await?;
        let now = h.now();
        let expires = plan.expires.ok_or(Invalid::State)?;
        valid(now, expires)?;
        if let Some(end) = c.drain {
            valid(now, end)?;
        }
        if now < active.due {
            return Ok(());
        }
        let envelope = active.drive.envelope;
        let (point, after) = if let Some(end) = c.drain {
            let Some(next) = self
                .pump
                .reduce(self.bus, h, active.point)
                .await
                .map_err(pump)?
            else {
                *plan = Plan::off(Reason::Disabled);
                return self.leave(c, h, true).await;
            };
            if !reduction(envelope, active.point, next.point) || now + next.after >= end {
                return Err(Fault::Feedback.into());
            }
            (next.point, next.after)
        } else {
            let step = self
                .pump
                .step(self.bus, h, active.point)
                .await
                .map_err(pump)?;
            if step.phase == Phase::Done {
                c.complete = Some(envelope.input);
                *plan = Plan::off(Reason::Finished);
                return self.leave(c, h, true).await;
            }
            active.phase = step.phase;
            (step.point, step.after)
        };
        valid(h.now(), expires)?;
        if after.is_zero() {
            return Err(Fault::Feedback.into());
        }
        if point != active.point {
            self.program(h, envelope, point).await?;
            active.point = point;
        }
        active.due = alarm(h.now(), after)?;
        if c.drain.is_some_and(|end| active.due >= end) {
            return Err(Fault::Feedback.into());
        }
        c.active = Some(active);
        Ok(())
    }
    async fn conventional<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
        p: &Plan,
    ) -> Result<()> {
        if p.route != Route::Off {
            valid(h.now(), p.expires.ok_or(Invalid::State)?)?;
        }
        if c.route == p.route {
            if p.route != Route::Off {
                self.primary.check(self.bus, h).await.map_err(primary)?;
            }
            return Ok(());
        }
        self.route(c, h, p.route).await
    }
    async fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
        r: Request,
    ) -> Result<Update> {
        let now = h.now();
        let choice = r.selected(self.usb.is_some(), self.wireless.is_some());
        let mut p = c.assess(now, r, choice)?;
        let env = if let Some((i, _)) = choice.filter(|_| p.target.is_some()) {
            self.envelope(i)?
        } else {
            None
        };
        let mut direct = c.decide(now, &mut p, env)?;
        let keep = c.active.is_some_and(|a| Some(a.drive) == direct);
        if r.intent == Intent::Release || c.drain.is_some() {
            if keep {
                if c.drain.is_none() {
                    c.drain = Some(alarm(now, c.cfg.timeouts.handoff)?);
                }
                p.reason = Reason::Releasing;
            } else {
                direct = None;
                p = Plan::off(Reason::Disabled);
            }
        }
        if let Some((i, fixed)) = c.pending() {
            let active = r.goal(i);
            if active.is_some_and(|g| g.fixed != fixed) {
                return Err(Fault::Contract.into());
            }
            if !keep {
                self.leave(c, h, active.is_some()).await?;
            }
        }
        if keep {
            self.feedback(c, h, &mut p, c.active.ok_or(Invalid::State)?)
                .await?;
        } else if let Some(d) = direct {
            self.enable(c, h, d, &p).await?;
        }
        if c.active.is_none() {
            self.conventional(c, h, &p).await?;
        }
        c.publish(h, h.now(), &p)
    }
    /// One worker operation. Renew the source and service the primary
    /// watchdog on every direct call, sampling the converter only when
    /// due. Never sleep across alarm periods. On failure, attempt both
    /// hardware cutoffs and require recovery.
    pub async fn service<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
        r: Request,
    ) -> Result<Update> {
        if !c.state.ready() {
            return Err(Invalid::State.into());
        }
        c.begin(h);
        match self.apply(c, h, r).await {
            Ok(update) => Ok(update),
            Err(e) => Err(self.fail(c, h, e).await),
        }
    }
    /// Stop the live converter, restore the fixed output, then isolate
    /// both paths. For an orderly wireless ramp, first run [`Intent::Release`]
    /// to completion. Report any physical detach before calling this.
    pub async fn stop<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
    ) -> Result<()> {
        if c.state == State::Stopped {
            return Ok(());
        }
        if !c.state.ready() {
            return Err(Invalid::State.into());
        }
        c.begin(h);
        let result = async {
            self.leave(c, h, true).await?;
            self.route(c, h, Route::Off).await
        }
        .await;
        if let Err(e) = result {
            return Err(self.fail(c, h, e).await);
        }
        c.idle(h, Route::Off);
        enter(h, &mut c.state, State::Stopped);
        Ok(())
    }
}
impl<
    B: ?Sized,
    M: Buck<B> + ?Sized,
    P: Pump<B> + ?Sized,
    U: Source<B> + ?Sized,
    W: Source<B> + ?Sized,
> Cooling<Hardware<'_, B, M, P, U, W>> for Cooler<'_, '_>
{
    type Error = Error;
    fn maximum(&self) -> u32 {
        self.maximum()
    }
    fn current(&self) -> u32 {
        self.current()
    }
    async fn cool<H: Sleep + Diag + ?Sized>(
        &mut self,
        hw: &mut Hardware<'_, B, M, P, U, W>,
        h: &H,
        state: u32,
    ) -> Result<()> {
        if state > self.maximum() {
            return Err(Invalid::Cooling.into());
        }
        if !self.controller.state.ready() {
            return Err(Invalid::State.into());
        }
        self.controller.level = state;
        hw.service(self.controller, h, self.request)
            .await
            .map(|_| ())
    }
}
