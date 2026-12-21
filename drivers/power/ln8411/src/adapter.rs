//! Interfaces for a shared charge controller. linux: ln8411_set_charging,
//! ln8411_wlc_ramp_down_vout, ln8411_gpio_set and ln8411_usb_tz_read_temp.
use crate::{
    Controller, Invalid, Mode, Ratio, Result, Source, State,
    direct::{Loop, Phase, Request, Supply, Target},
};
use charger::{Cycle, Envelope, Point, Pump, Reduction, Step};
use core::time::Duration;
use hw::{Diag, Sleep};
use i2c::I2c;
/// Optional wireless rollback profile. A zero floor selects the
/// measured pack and negotiated source limits alone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ramp {
    /// Additional lower bound on the last wireless output.
    pub floor_uv: u32,
    /// Settling interval between programming steps.
    pub after: Duration,
}
fn request(point: Point) -> Request {
    Request {
        uv: point.uv,
        ua: point.ua,
    }
}
const fn point(r: Request) -> Point {
    Point { uv: r.uv, ua: r.ua }
}
pub(crate) fn parts(envelope: Envelope, cycle: Cycle) -> Result<(Supply, Target)> {
    let ratio = match cycle.ratio {
        charger::Ratio::Two => Ratio::Two,
        charger::Ratio::Four => Ratio::Four,
    };
    let (source, current_step) = match envelope.input {
        charger::Input::Usb => (Source::Usb, 50_000_u32),
        charger::Input::Wireless => (Source::Wireless, 1_000_u32),
    };
    // Every setting the loop can emit must be exactly representable.
    if envelope.step_uv == 0
        || envelope.step_ua == 0
        || !source.step().is_multiple_of(envelope.step_uv)
        || !current_step.is_multiple_of(envelope.step_ua)
    {
        return Err(Invalid::Supply.into());
    }
    let limits = envelope.limits;
    Ok((
        Supply {
            source,
            min_uv: envelope.min_uv,
            max_uv: limits.max_uv.min(ratio.ovp_uv() - 1),
            max_ua: limits.max_ua.min(ratio.ocp_ua() - 1),
            max_uw: limits.max_uw,
        },
        Target {
            ratio,
            float_uv: cycle.float_uv,
            input_ua: cycle.input_ua,
            topoff_ua: cycle.topoff_ua,
        },
    ))
}
/// Estimate a legal preset using the caller's pack sample. The actual
/// preparation samples the converter again before opening its gate.
pub fn preset(source: Envelope, cycle: Cycle) -> Result<Point> {
    let (supply, target) = parts(source, cycle)?;
    Ok(point(Loop::new(supply, target, cycle.pack_uv)?.request()))
}
/// Converter binding. Keep the input path isolated on entry. A stopped
/// converter is initialized on the next [`Pump::prepare`]. Reuse the
/// binding across ticks or reborrow the same controller and profile.
pub struct Converter<'a> {
    /// Exclusive converter owner.
    pub controller: &'a mut Controller,
    /// Controlled shutdown, only for a live wireless source.
    pub ramp: Option<Ramp>,
}
impl<B: I2c + ?Sized> Pump<B> for Converter<'_> {
    type Error = crate::Error;
    async fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        source: Envelope,
        cycle: Cycle,
    ) -> Result<Point> {
        if self.ramp.is_some_and(|r| r.after.is_zero()) {
            return Err(Invalid::Target.into());
        }
        let (supply, target) = parts(source, cycle)?;
        Loop::new(supply, target, cycle.pack_uv)?;
        if matches!(self.controller.state(), State::Attached | State::Stopped)
            || self.controller.revision().is_none()
        {
            self.controller.start(b, h).await?;
        }
        self.controller
            .prepare(b, h, supply, target)
            .await
            .map(point)
    }
    async fn enable<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        confirmed: Point,
    ) -> Result<()> {
        self.controller.enable(b, h, request(confirmed)).await
    }
    async fn step<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        confirmed: Point,
    ) -> Result<Step> {
        let next = self.controller.tick(b, h, request(confirmed)).await?;
        let phase = match next.phase {
            Phase::Ramp => charger::Phase::Ramp,
            Phase::ConstantCurrent => charger::Phase::Current,
            Phase::ConstantVoltage => charger::Phase::Voltage,
            Phase::Done => charger::Phase::Done,
        };
        Ok(Step {
            phase,
            point: point(next.request),
            after: next.after,
        })
    }
    async fn reduce<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        confirmed: Point,
    ) -> Result<Option<Reduction>> {
        if self.controller.state() != State::Charging {
            return Err(Invalid::State.into());
        }
        let Some(ramp) = self.ramp else {
            return Ok(None);
        };
        if ramp.after.is_zero() {
            return Err(Invalid::Target.into());
        }
        if !matches!(
            self.controller.mode(),
            Some(Mode::Forward(Source::Wireless, _))
        ) {
            return Ok(None);
        }
        let next = self
            .controller
            .reduce(b, h, request(confirmed), ramp.floor_uv)
            .await?;
        Ok(next.map(|p| Reduction {
            point: point(p),
            after: ramp.after,
        }))
    }
    async fn stop<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<()> {
        if self.controller.mode() == Some(Mode::Reverse) {
            return Err(Invalid::State.into());
        }
        // No hardware writes are permitted before identification.
        // A cancelled read or rejected preset leaves the initially
        // isolated converter untouched. Never send a shutdown command
        // to an unidentified part.
        if self.controller.revision().is_none() {
            return Ok(());
        }
        self.controller.stop(b, h).await
    }
}
/// Virtual active-high enable line for reverse wireless power.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reverse;
impl<B: I2c + ?Sized> gpio::Output<B> for Controller {
    type Pin = Reverse;
    type Error = crate::Error;
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        _: Reverse,
        high: bool,
    ) -> Result<()> {
        if matches!(self.mode(), Some(Mode::Forward(..))) {
            return Err(Invalid::State.into());
        }
        match (high, self.state()) {
            (true, State::Reverse) => self.monitor(b, h).await.map(|_| ()),
            (true, State::Idle) => self.reverse(b, h).await,
            (true, State::Stopped | State::Attached) => {
                self.start(b, h).await?;
                self.reverse(b, h).await
            }
            (false, State::Idle | State::Stopped) => Ok(()),
            // Both initial reset and restoration of standby can be
            // cancelled before the reverse mode is recorded.
            (false, State::Starting) => self.start(b, h).await,
            (false, State::Changing | State::Reset | State::Reverse | State::Failed)
                if self.revision().is_some() =>
            {
                self.stop(b, h).await?;
                self.start(b, h).await
            }
            _ => Err(Invalid::State.into()),
        }
    }
}
impl<B: I2c + ?Sized> gpio::Input<B> for Controller {
    type Pin = Reverse;
    type Error = crate::Error;
    async fn sense<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        _: Reverse,
    ) -> Result<bool> {
        match self.state() {
            State::Reverse => self.monitor(b, h).await.map(|_| true),
            State::Idle | State::Stopped | State::Prepared | State::Charging => Ok(false),
            _ => Err(Invalid::State.into()),
        }
    }
}
/// Converter die temperature zone. Refresh via [`Controller::sample`]
/// or a successful monitored tick. Invalidate expired readings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Die;
impl thermal::Zones for Controller {
    type Id = Die;
    fn cached_temperature(&self, _: Die) -> Option<i32> {
        self.temperature()
    }
}
