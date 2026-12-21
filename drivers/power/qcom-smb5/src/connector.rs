//! Connector thermistors, overtemperature shutdown and CC detection.
//!
//! Use [`Controller::monitor`] or [`crate::policy::Port::monitor`] at the
//! qualified cadence. A pending trip survives release of the temporary
//! transport borrows. After cancellation complete [`Controller::protect`].
//! Independently stop a secondary and any PD or QC session before
//! enabling a discharge path. Disconnect source hardware externally.
//!
//! linux: qpnp-smb5.c, oplus_usbtemp_monitor_main and smb5-lib.c,
//! oplus_ccdetect_work and oplus_usbtemp_clear_dischg.
use crate::{
    Controller, Error, Fault, Invalid, Partner, Result, Role,
    error::bus,
    io::{checked, expect},
    regs::{CHG_ENABLE, CMD_IL, OTG, RT_STS, TYPE_C_MODE, USB_OPTIONS_1, VCONN},
    secondary::combine,
};
use adc::Voltage;
use gpio::Line;
use hw::{Diag, Instant, Kind, Sleep, error::BusError, lifecycle::enter};
use spmi::Spmi;
mod discharge;
mod moisture;
pub use moisture::{Moisture, Scan, Timing};
pub(crate) mod sensors;
pub use discharge::{Discharge, Drain, Path};
pub use sensors::{Limits, Monitor, Probe, Reading, Rise, Sampling, Scale};
/// Physical probe index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// First channel.
    First,
    /// Second channel.
    Second,
}
/// Reason to inhibit the port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cause {
    /// Confirmed absolute threshold.
    Hot(Side),
    /// Confirmed rate of rise with respect to pack temperature.
    Rise(Side),
    /// Invalid thermistor, interrupted measurement or bus error.
    Monitor,
    /// External thermal manager or hardware alarm.
    External,
    /// Type-C moisture comparator.
    Water,
}
/// Persistent electrical interlock, independent of charger ownership.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No connector inhibition.
    Clear,
    /// Measurement requires completion or explicit shutdown.
    Sampling,
    /// Withdrawing all enables.
    Blocking,
    /// PMIC cutoffs confirmed. Any independent enables still need cleanup.
    Blocked,
    /// External line active or its deassertion unconfirmed.
    Discharging,
    /// Checking both probe readings and the detached port.
    Recovering,
    /// PMIC cutoff not confirmed. Retry [`Controller::protect`].
    Failed,
}
hw::staged! {
    State{Clear=>Running,Sampling=>Configured,Blocking=>Configured,Blocked=>Stopped,Discharging=>Configured,Recovering=>Configured,Failed=>Failed,}
}
pub(crate) struct Protection {
    state: State,
    cause: Option<Cause>,
    sensor: Option<u8>,
    wet: bool,
    blocked: bool,
    retry: Option<Instant>,
}
impl Protection {
    pub(crate) const CLEAR: Self = Self {
        state: State::Clear,
        cause: None,
        sensor: None,
        wet: false,
        blocked: false,
        retry: None,
    };
    pub(crate) fn clear(&self) -> Result<()> {
        if self.state == State::Clear {
            Ok(())
        } else {
            Err(Invalid::Conflict.into())
        }
    }
}
impl Controller {
    /// Electrical permission and active reason. A new probe preserves
    /// the latch until the port has been independently checked.
    pub const fn protection(&self) -> (State, Option<Cause>) {
        (self.protection.state, self.protection.cause)
    }
    /// Confirmed alarm or conversion fault. Retry all cutoff operations
    /// after a partial failure. Hardware and GPIO enables outside this
    /// PMIC remain the responsibility of their respective owners.
    pub async fn protect<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cause: Cause,
    ) -> Result<()> {
        let p = self.active()?;
        if self.protection.state == State::Discharging {
            return Err(Invalid::Conflict.into());
        }
        self.protection.cause = Some(cause);
        self.protection.wet |= cause == Cause::Water;
        enter(h, &mut self.protection.state, State::Blocking);
        self.qc.interrupt(h);
        let mut outcome = self.suspend_usb(b, h).await;
        for (page, r, mask, value) in [
            (p.dcdc, OTG, 1, 0),
            (p.typec, VCONN, 2, 0),
            (p.usb, USB_OPTIONS_1, 0x20, 0),
        ] {
            let off = checked(b, h, page, r, mask, value).await;
            outcome = combine(outcome, off);
        }
        // Cut off power first. If a legacy reset is underway, keep
        // CC disabled for its remaining interval before presenting Rd.
        let sink = async {
            self.legacy.finish(b, h).await?;
            checked(b, h, p.typec, TYPE_C_MODE, 31, Role::Sink.bits()).await
        }
        .await;
        outcome = combine(outcome, sink);
        outcome = combine(outcome, self.restore_sbu(b, h).await);
        if outcome.is_ok() {
            self.protection.blocked = true;
        }
        enter(
            h,
            &mut self.protection.state,
            if outcome.is_ok() {
                State::Blocked
            } else {
                State::Failed
            },
        );
        outcome
    }
    /// Sample both thermistors with an independent fresh pack reading
    /// in millidegrees Celsius. A positive result names the cause of
    /// an already-applied cutoff. An error also inhibits the port.
    pub async fn monitor<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized, A: Voltage<B> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        adc: &mut A,
        sensors: &mut Monitor<'_, A::Channel>,
        pack: i32,
    ) -> Result<Option<Cause>> {
        self.active()?;
        self.protection.clear()?;
        enter(h, &mut self.protection.state, State::Sampling);
        let result = sensors.assess(b, h, adc, pack).await;
        match result {
            Ok(None) => enter(h, &mut self.protection.state, State::Clear),
            Ok(Some(cause)) => self.protect(b, h, cause).await?,
            Err(e) => {
                sensors.invalidate();
                let off = self.protect(b, h, Cause::Monitor).await;
                if e != Error::Gone {
                    off?;
                }
                return Err(e);
            }
        }
        result
    }
    async fn isolated<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let p = self.active()?;
        self.unleased()?;
        self.qc.unowned()?;
        if !self.gate(b, h).await?.inhibited() {
            return Err(Invalid::Conflict.into());
        }
        for (page, r, mask, value) in [
            (p.charger, CHG_ENABLE, 1, 0),
            (p.usb, CMD_IL, 1, 1),
            (p.dcdc, OTG, 1, 0),
            (p.typec, VCONN, 2, 0),
            (p.typec, TYPE_C_MODE, 31, Role::Sink.bits()),
        ] {
            expect(b, h, page, r, mask, value).await?;
        }
        Ok(())
    }
    async fn detached<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let port = self.port(b, h).await?;
        let rt = self.cfg.pages.usb.byte(b, h, RT_STS).await.map_err(bus)?;
        if port.water
            || port.source
            || port.vbus_error
            || port.partner != Partner::Detached
            || rt & 0x3f != 0
        {
            return Err(Fault::Cooling.into());
        }
        Ok(())
    }
    /// Release a trip only after cool observations on both sides with
    /// the USB cable removed. Charging, input and boost stay disabled.
    pub async fn recover_connector<
        B: Spmi + ?Sized,
        H: Sleep + Diag + ?Sized,
        A: Voltage<B> + ?Sized,
    >(
        &mut self,
        b: &mut B,
        h: &H,
        adc: &mut A,
        sensors: &mut Monitor<'_, A::Channel>,
    ) -> Result<()> {
        if self.protection.state != State::Blocked {
            return Err(Invalid::State.into());
        }
        if self.protection.wet {
            return Err(Fault::Water.into());
        }
        self.isolated(b, h).await?;
        enter(h, &mut self.protection.state, State::Recovering);
        let result = async {
            self.detached(b, h).await?;
            sensors.cool(b, h, adc).await?;
            self.isolated(b, h).await?;
            self.detached(b, h).await
        }
        .await;
        if result.is_ok() {
            self.protection.cause = None;
            self.protection.blocked = false;
            enter(h, &mut self.protection.state, State::Clear);
        } else {
            enter(h, &mut self.protection.state, State::Blocked);
        }
        result
    }
}
fn gpio(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Gpio(k).into(),
    }
}
/// Thermal vote binding for this port. State one cuts the path. State
/// zero requires confirmed cooldown and unplug before releasing it.
pub struct Cooling<'a, 's, A: ?Sized, C> {
    /// PMIC and persistent cutoff latch.
    pub controller: &'a mut Controller,
    /// ADC engine on the same transport.
    pub adc: &'a mut A,
    /// Physical connector probes.
    pub sensors: &'a mut Monitor<'s, C>,
}
impl<B: Spmi + ?Sized, A: Voltage<B, Channel = C> + ?Sized, C: Copy> thermal::Cooling<B>
    for Cooling<'_, '_, A, C>
{
    type Error = Error;
    fn maximum(&self) -> u32 {
        1
    }
    fn current(&self) -> u32 {
        u32::from(self.controller.protection.blocked)
    }
    async fn cool<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H, state: u32) -> Result<()> {
        match (state, self.controller.protection.state) {
            (0, State::Clear) | (1, State::Blocked | State::Discharging) => Ok(()),
            (0, _) => {
                self.controller
                    .recover_connector(b, h, self.adc, self.sensors)
                    .await
            }
            (1, _) => self.controller.protect(b, h, Cause::External).await,
            _ => Err(Invalid::Range.into()),
        }
    }
}
/// Debounced detector sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Signal {
    /// Detector asserted.
    pub connected: bool,
    /// Different from the preceding committed level.
    pub changed: bool,
}
/// External cable detector. Latch both edges in the IRQ path, then
/// sample in a worker. Bind local or bus-backed pins via [`gpio::Input`].
pub struct Detect<P> {
    key: gpio::Key,
    line: Line<P>,
}
impl<P: Copy> Detect<P> {
    /// linux: CCDETECT_DELAY_MS.
    pub const DEBOUNCE: core::time::Duration = hw::time::ms(50);
    /// Supply the actual physical polarity and a stable interval.
    pub const fn new(line: Line<P>, period: core::time::Duration) -> Self {
        Self {
            key: gpio::Key::new(period),
            line,
        }
    }
    /// Call once on startup, on resume and for each captured edge.
    pub fn edge(&mut self, at: Instant) {
        self.key.edge(at);
    }
    /// Nearest worker deadline after all observed edges.
    pub const fn deadline(&self) -> Option<Instant> {
        self.key.deadline()
    }
    /// Returns a stable level only after a queued edge has settled.
    /// Keep a failed read queued for a retry after bus recovery.
    pub async fn sample<B: ?Sized, H: Sleep + Diag + ?Sized, G: gpio::Input<B, Pin = P> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pins: &mut G,
    ) -> Result<Option<Signal>>
    where
        G::Error: BusError,
    {
        if self.deadline().is_none_or(|at| at > h.now()) {
            return Ok(None);
        }
        let level = self.line.sense(pins, b, h).await.map_err(gpio)?;
        let changed = self.key.commit(level).is_some();
        Ok(Some(Signal {
            connected: level,
            changed,
        }))
    }
    /// Apply the committed detector input after role and charger cleanup.
    /// An explicit host request can retain DRP while the port is idle.
    pub async fn route<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        ctrl: &mut Controller,
        b: &mut B,
        h: &H,
        host: bool,
    ) -> Result<Role> {
        if self.deadline().is_some() {
            return Err(Fault::Unstable.into());
        }
        let role = if self.key.pressed() || host {
            Role::Dual
        } else {
            Role::Sink
        };
        ctrl.role(b, h, role).await?;
        Ok(role)
    }
}
