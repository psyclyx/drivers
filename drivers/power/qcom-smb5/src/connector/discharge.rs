//! Optional external discharge output. The electrical path, polarity,
//! limits and ability to interrupt a source must be known to the host.
//! linux: oplus_dischg_gpio_init and oplus_usbtemp_clear_dischg.
use super::{State, gpio};
use crate::{Controller, Error, Fault, Invalid, Result, Wait, io::adc as conversion};
use adc::Voltage;
use core::{num::NonZeroU8, time::Duration};
use gpio::{Input, Line, Output};
use hw::{
    Bound, Diag, Sleep,
    error::BusError,
    lifecycle::enter,
    wait::{Paced, delay},
};
use spmi::Spmi;
/// Electrical capability of the externally controlled path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Path {
    /// Passive bleeder. Require confirmed physical detach.
    Residual,
    /// Independent current-limited hardware that isolates an attached
    /// source before discharging. The host must validate this capability
    /// and the maximum VBUS rating of the entire path.
    Isolating,
}
/// Hardware limits and settling. VBUS must be sampled on the side of
/// the connector being discharged. Hold all other sources disconnected.
#[derive(Clone, Copy, Debug)]
pub struct Discharge<C, P> {
    /// Enable output, with physical polarity.
    pub line: Line<P>,
    /// Voltage channel.
    pub vbus: C,
    /// Qualified path.
    pub path: Path,
    /// Input voltage rating in microvolts.
    pub maximum_uv: u32,
    /// Target in microvolts before reporting completion.
    pub safe_uv: u32,
    /// Fresh conversions per poll.
    pub samples: NonZeroU8,
    /// Optional digital output readback after this delay.
    pub readback: Option<Duration>,
    /// Upper bound on waiting for VBUS to fall.
    pub fall: Bound,
}
/// A short-lived control binding. Rebind the same physical enable
/// after cancellation or a failed [`Self::stop`].
pub struct Drain<'a, B: ?Sized, A: Voltage<B> + ?Sized, G: Input<B> + ?Sized> {
    controller: &'a mut Controller,
    b: &'a mut B,
    adc: &'a mut A,
    pins: &'a mut G,
    cfg: Discharge<A::Channel, G::Pin>,
}
impl Controller {
    /// Bind the application-qualified external circuit and VBUS ADC.
    pub fn discharge<'a, B: ?Sized, A: Voltage<B> + ?Sized, G: Input<B> + ?Sized>(
        &'a mut self,
        b: &'a mut B,
        adc: &'a mut A,
        pins: &'a mut G,
        cfg: Discharge<A::Channel, G::Pin>,
    ) -> Drain<'a, B, A, G> {
        Drain {
            controller: self,
            b,
            adc,
            pins,
            cfg,
        }
    }
}
impl<
    B: Spmi + ?Sized,
    A: Voltage<B> + ?Sized,
    G: Input<B> + Output<B, Pin = <G as Input<B>>::Pin> + ?Sized,
> Drain<'_, B, A, G>
where
    <G as Input<B>>::Error: BusError,
    <G as Output<B>>::Error: BusError,
{
    async fn level<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<u32> {
        let v = adc::measure(self.adc, self.b, h, self.cfg.vbus, self.cfg.samples)
            .await
            .map_err(conversion)?;
        if v.max > self.cfg.maximum_uv {
            return Err(Fault::Voltage(v.max).into());
        }
        Ok(v.max)
    }
    async fn drive<H: Sleep + Diag + ?Sized>(&mut self, h: &H, on: bool) -> Result<()> {
        self.cfg
            .line
            .drive(self.pins, self.b, h, on)
            .await
            .map_err(gpio)?;
        if let Some(settle) = self.cfg.readback {
            delay(h, settle).await;
            if self
                .cfg
                .line
                .sense(self.pins, self.b, h)
                .await
                .map_err(gpio)?
                != on
            {
                return Err(Fault::Discharge.into());
            }
        }
        Ok(())
    }
    async fn fall<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.drive(h, true).await?;
        let mut poll = Paced::start(h, Wait::Bleed, self.cfg.fall);
        loop {
            if self.cfg.path == Path::Residual {
                self.controller.detached(self.b, h).await?;
            }
            let uv = self.level(h).await?;
            if uv <= self.cfg.safe_uv {
                return poll.ready(Ok(()));
            }
            poll.not_yet(uv).await?;
        }
    }
    /// Verify isolation, check the voltage rating, assert the enable
    /// and wait for VBUS to drop. A successful call leaves the path
    /// active. Call [`Self::stop`] before allowing reconnection.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.cfg.maximum_uv <= self.cfg.safe_uv {
            return Err(Invalid::Range.into());
        }
        if self.controller.protection.state != State::Blocked {
            return Err(Invalid::State.into());
        }
        self.controller.isolated(self.b, h).await?;
        self.level(h).await?;
        if self.cfg.path == Path::Residual {
            self.controller.detached(self.b, h).await?;
        }
        enter(h, &mut self.controller.protection.state, State::Discharging);
        if let Err(e) = self.fall(h).await {
            let off = self.stop(h).await;
            return Err(if e == Error::Gone {
                e
            } else {
                off.err().unwrap_or(e)
            });
        }
        Ok(())
    }
    /// Deassert even if an earlier assertion or status check was lost.
    /// The connector remains blocked after confirmed deassertion.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.controller.protection.state != State::Discharging {
            return Err(Invalid::State.into());
        }
        self.drive(h, false).await?;
        enter(h, &mut self.controller.protection.state, State::Blocked);
        Ok(())
    }
}
