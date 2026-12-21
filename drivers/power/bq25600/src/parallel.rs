//! Primary current handoff and charge enable control.
//! linux: oplus_bq25600_slave.c, bq2560x_usb_suspend,
//! bq2560x_parallel_set_chg_suspend and bq2560x_set_usb_chg_current.
use crate::{Controller, Error, Fault, Invalid, Ovp, Profile, Result, State, Variant, Watchdog};
use charger::{
    Load,
    secondary::{Bus, Device, Grant, Role, Supply},
};
use core::time::Duration;
use gpio::{Input, Line, Output};
use hw::{Diag, Kind, Sleep, error::BusError, lifecycle::enter, wait::delay};
use i2c::I2c;

impl Ovp {
    /// Absolute input protection threshold.
    pub const fn microvolts(self) -> u32 {
        match self {
            Self::V5_5 => 5_500_000,
            Self::V6_5 => 6_500_000,
            Self::V10_5 => 10_500_000,
            Self::V14 => 14_000_000,
        }
    }
}
fn clip(limit: u16, micro: u32) -> u16 {
    u32::from(limit).min(micro / 1000) as u16
}
/// Apply the remaining budgets to a BQ25600/D profile.
pub fn plan(profile: Profile, grant: Grant) -> Result<(Profile, Load)> {
    plan_for(Variant::Bq25600, profile, grant)
}
/// Apply the remaining budgets to the selected part's maximum profile.
/// Round each ceiling down, including precharge and the special voltage
/// code. Reject an unsafe input or a budget below the smallest step.
pub fn plan_for(variant: Variant, mut profile: Profile, grant: Grant) -> Result<(Profile, Load)> {
    let voltage = grant.feed().point.uv;
    if grant.role() != Role::Parallel
        || grant.feed().supply == Supply::Wireless
        || voltage >= profile.ovp.microvolts()
        || profile.fields_for(variant).is_none()
        || voltage <= u32::from(profile.input_mv.div_ceil(100)) * 100_000
    {
        return Err(Invalid::Profile.into());
    }
    let cap = grant.remaining();
    profile.battery_mv = clip(profile.battery_mv, cap.float_uv);
    profile.input_ma = clip(profile.input_ma, cap.input_ua) / 100 * 100;
    profile.charge_ma = clip(profile.charge_ma, cap.charge_ua) / 60 * 60;
    profile.precharge_ma = profile.precharge_ma.min(profile.charge_ma);
    if let Some(term) = profile.termination_ma {
        profile.termination_ma = Some(term.min(profile.charge_ma));
    }
    let code = variant
        .voltage_code(profile.battery_mv)
        .ok_or(Invalid::Profile)?;
    profile.battery_mv = variant.voltage_mv(code);
    let load = Load {
        float_uv: u32::from(profile.battery_mv) * 1000,
        input_ua: u32::from(profile.input_ma) * 1000,
        charge_ua: u32::from(profile.charge_ma) * 1000,
    };
    if !grant.allows(load) || profile.fields_for(variant).is_none() {
        return Err(Invalid::Profile.into());
    }
    Ok((profile, load))
}
fn ready(status: crate::Status) -> Result<()> {
    let alarms = status.live.0 | status.history.0;
    if alarms != 0 {
        return Err(Fault::Latched(alarms).into());
    }
    if !status.present || !status.good || status.thermal || status.acov {
        return Err(Fault::Supply.into());
    }
    Ok(())
}
fn pin(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Gpio(k).into(),
    }
}
/// Parallel charger with an externally driven CE pin. Bind the pin in
/// its inactive state before probing. The hardware input and control
/// buses can be independent. Reuse the same maximum and wiring for
/// every operation within one grant.
pub struct Parallel<'a, T, G: ?Sized> {
    /// Physical charger.
    pub controller: &'a mut Controller,
    /// Maximum profile after independent qualification.
    pub maximum: Profile,
    /// Pin provider on the primary transport.
    pub pins: &'a mut G,
    /// Physical enable. Supply the actual polarity.
    pub ce: Line<T>,
    /// Delay before physical readback. Use `None` for output-only pads.
    pub readback: Option<Duration>,
}
impl<T: Copy, G: ?Sized> Parallel<'_, T, G> {
    async fn drive<P: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut P,
        h: &H,
        on: bool,
    ) -> Result<()>
    where
        G: Input<P, Pin = T> + Output<P, Pin = T>,
        <G as Input<P>>::Error: BusError,
        <G as Output<P>>::Error: BusError,
    {
        self.ce.drive(self.pins, b, h, on).await.map_err(pin)?;
        if let Some(d) = self.readback {
            delay(h, d).await;
            if self.ce.sense(self.pins, b, h).await.map_err(pin)? != on {
                return Err(Fault::Enable.into());
            }
        }
        Ok(())
    }
    fn verify(&self, grant: Grant) -> Result<()> {
        let variant = self.controller.variant();
        if self.controller.grant != Some(grant)
            || plan_for(variant, self.maximum, grant)?
                .0
                .fields_for(variant)
                != Some(self.controller.profile)
        {
            return Err(Invalid::Profile.into());
        }
        Ok(())
    }
    async fn monitor<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let c = &mut *self.controller;
        if c.state() != State::Enabled {
            return Err(Invalid::State.into());
        }
        ready(c.status(b, h).await?)?;
        c.check_path(b, h, true).await?;
        c.verify(b, h).await?;
        if self.maximum.watchdog != Watchdog::Disabled {
            c.kick(b, h).await?;
        }
        Ok(())
    }
}
impl<P: ?Sized, B: I2c + ?Sized, T: Copy, G: Input<P, Pin = T> + Output<P, Pin = T> + ?Sized>
    Device<P, B> for Parallel<'_, T, G>
where
    <G as Input<P>>::Error: BusError,
    <G as Output<P>>::Error: BusError,
{
    type Error = Error;
    fn role(&self) -> Role {
        Role::Parallel
    }
    fn plan(&self, grant: Grant) -> Result<Load> {
        plan_for(self.controller.variant(), self.maximum, grant).map(|p| p.1)
    }
    async fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, P, B>,
        h: &H,
        grant: Grant,
    ) -> Result<()> {
        let profile = plan_for(self.controller.variant(), self.maximum, grant)?.0;
        if !matches!(self.controller.state(), State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.drive(b.control, h, false).await?;
        self.controller.configure(profile)?;
        self.controller.start(b.device, h).await?;
        self.controller.grant = Some(grant);
        Ok(())
    }
    async fn enable<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, P, B>,
        h: &H,
        grant: Grant,
    ) -> Result<()> {
        self.verify(grant)?;
        if self.controller.state() != State::Idle {
            return Err(Invalid::State.into());
        }
        let result = async {
            self.controller.enable(b.device, h).await?;
            // HIZ is now released. Check PG before asserting CE.
            ready(self.controller.status(b.device, h).await?)?;
            // Source detection can replace IINDPM as PG rises. Do not
            // drive CE on the strength of the earlier, pre-PG readback.
            self.controller.verify(b.device, h).await?;
            self.drive(b.control, h, true).await?;
            self.monitor(b.device, h).await
        }
        .await;
        if let Err(e) = result {
            let off = self.stop(b, h).await;
            return Err(if e == Error::Gone {
                e
            } else {
                off.err().unwrap_or(e)
            });
        }
        Ok(())
    }
    async fn check<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, P, B>,
        h: &H,
        grant: Grant,
    ) -> Result<()> {
        let result = async {
            self.verify(grant)?;
            if self.readback.is_some()
                && !self.ce.sense(self.pins, b.control, h).await.map_err(pin)?
            {
                return Err(Fault::Enable.into());
            }
            self.monitor(b.device, h).await
        }
        .await;
        if let Err(e) = result {
            let off = self.stop(b, h).await;
            return Err(if e == Error::Gone {
                e
            } else {
                off.err().unwrap_or(e)
            });
        }
        Ok(())
    }
    async fn stop<H: Sleep + Diag + ?Sized>(&mut self, b: &mut Bus<'_, P, B>, h: &H) -> Result<()> {
        let inactive = self.drive(b.control, h, false).await;
        let stopped = if self.controller.detected().is_some() {
            self.controller.stop(b.device, h).await
        } else {
            // Identity and boost checks precede the first configuration write.
            enter(h, &mut self.controller.state, State::Stopped);
            Ok(())
        };
        if stopped == Err(Error::Gone) {
            return stopped;
        }
        inactive.and(stopped)
    }
}
