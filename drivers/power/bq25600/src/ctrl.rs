//! Parallel charge control. linux: oplus_bq25600_slave.c.
use crate::{
    Detected, Error, Fault, Invalid, Profile, Result, Status, Unsupported, Variant,
    error::bus,
    wire::{self, Fields},
};
use hw::{Diag, Sleep, lifecycle::enter};
use i2c::{Addr, Client, I2c};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Before identification.
    Attached,
    /// Verifying the profile with charging inhibited.
    Configuring,
    /// Programmed with charging inhibited.
    Idle,
    /// Charge requested by host.
    Enabled,
    /// Consuming fault history. A cancelled sample may hide a watchdog reset.
    Sampling,
    /// Input disconnected.
    Stopped,
    /// Check CE and repeat initialization.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Configuring => Handoff,
        Idle => Configured,
        Enabled => Running,
        Sampling => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Per-client configuration.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Address on the selected bus.
    pub addr: Addr,
    /// Power policy for this charger.
    pub profile: Profile,
}
/// Exclusive owner of one device.
pub struct Controller {
    c: Client,
    variant: Variant,
    pub(crate) profile: Fields,
    pub(crate) grant: Option<charger::secondary::Grant>,
    pub(crate) state: State,
    detected: Option<Detected>,
}
impl Controller {
    /// Validate BQ25600/D limits without touching hardware.
    pub fn new(cfg: Config) -> Result<Self> {
        Self::with_variant(cfg, Variant::Bq25600)
    }
    /// Select the fitted chip's voltage table and expected part number.
    /// The caller must distinguish BQ25601D from BQ25601 out of band.
    pub fn with_variant(cfg: Config, variant: Variant) -> Result<Self> {
        Ok(Self {
            c: Client::new(cfg.addr),
            variant,
            profile: cfg
                .profile
                .fields_for(variant)
                .ok_or(Error::Invalid(Invalid::Profile))?,
            grant: None,
            state: State::Attached,
            detected: None,
        })
    }
    /// Selected voltage table, unchanged across stops and reprobes.
    pub const fn variant(&self) -> Variant {
        self.variant
    }
    /// Last lifecycle transition.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Part identified by the last probe.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Replace the profile after stopping. Invalid settings leave the old
    /// profile intact. Call start to commit and verify the new limits.
    pub fn configure(&mut self, profile: Profile) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.grant = None;
        self.profile = profile
            .fields_for(self.variant)
            .ok_or(Error::Invalid(Invalid::Profile))?;
        Ok(())
    }
    /// Probe, disconnect the input and apply the validated profile.
    /// Failure leaves charging inhibited by the platform CE GPIO.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Detected> {
        enter(h, &mut self.state, State::Configuring);
        self.detected = None;
        self.grant = None;
        let r = self.init(b, h).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Idle
            } else {
                State::Failed
            },
        );
        r
    }
    async fn init<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Detected> {
        let part = self
            .variant
            .detect(self.c.read_reg8(b, h, wire::PART).await.map_err(bus)?)?;
        let power = self.c.read_reg8(b, h, wire::POWER).await.map_err(bus)?;
        if power & wire::BOOST != 0 {
            return Err(Error::Unsupported(Unsupported::Boost));
        }
        self.detected = Some(part);
        self.inhibit(b, h).await?;
        for (reg, mask, bits) in self.profile {
            self.c
                .update_reg8(b, h, reg, mask, bits)
                .await
                .map_err(bus)?;
        }
        self.verify(b, h).await?;
        Ok(part)
    }
    pub(crate) async fn verify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        for (reg, mask, bits) in self.profile {
            if self.c.read_reg8(b, h, reg).await.map_err(bus)? & mask != bits {
                return Err(Error::Device(Fault::Mismatch(reg)));
            }
        }
        Ok(())
    }
    async fn inhibit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.c
            .update_reg8(b, h, wire::POWER, wire::CHARGE | wire::KICK, 0)
            .await
            .map_err(bus)?;
        self.c
            .update_reg8(b, h, wire::INPUT, wire::HIZ, wire::HIZ)
            .await
            .map_err(bus)?;
        self.check_path(b, h, false).await
    }
    pub(crate) async fn check_path<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        enabled: bool,
    ) -> Result<()> {
        let power = self.c.read_reg8(b, h, wire::POWER).await.map_err(bus)?;
        let input = self.c.read_reg8(b, h, wire::INPUT).await.map_err(bus)?;
        if power & wire::BOOST != 0 || (power & wire::CHARGE != 0) != enabled {
            return Err(Error::Device(Fault::Mismatch(wire::POWER)));
        }
        if (input & wire::HIZ == 0) != enabled
            || (enabled
                && self
                    .profile
                    .iter()
                    .any(|&(reg, mask, bits)| reg == wire::INPUT && input & mask != bits))
        {
            return Err(Error::Device(Fault::Mismatch(wire::INPUT)));
        }
        Ok(())
    }
    /// Recheck the profile and latched faults before connecting the input.
    /// CHG_CONFIG is the last write. Assert CE only after success.
    pub async fn enable<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Idle {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.connect(b, h).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Enabled
            } else {
                State::Failed
            },
        );
        r
    }
    async fn connect<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let status = self.read_status(b, h).await?;
        let fault = status.history.0 | status.live.0;
        if fault != 0 {
            return Err(Error::Device(Fault::Latched(fault)));
        }
        self.verify(b, h).await?;
        let power = self.c.read_reg8(b, h, wire::POWER).await.map_err(bus)?;
        if power & (wire::BOOST | wire::CHARGE) != 0 {
            return Err(Error::Device(Fault::Mismatch(wire::POWER)));
        }
        self.c
            .update_reg8(b, h, wire::INPUT, wire::HIZ, 0)
            .await
            .map_err(bus)?;
        self.c
            .write_reg8(b, h, wire::POWER, (power & !wire::KICK) | wire::CHARGE)
            .await
            .map_err(bus)?;
        self.check_path(b, h, true).await
    }
    /// Service the host watchdog. The caller supplies the scheduling.
    pub async fn kick<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Idle | State::Enabled) {
            return Err(Error::Invalid(Invalid::State));
        }
        let power = self.c.read_reg8(b, h, wire::POWER).await.map_err(bus)?;
        self.c
            .write_reg8(b, h, wire::POWER, power | wire::KICK)
            .await
            .map_err(bus)
    }
    async fn read_status<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        let s = self.c.read_reg8(b, h, wire::STATUS).await.map_err(bus)?;
        let dpm = self.c.read_reg8(b, h, wire::DPM).await.map_err(bus)?;
        let history = self.c.read_reg8(b, h, wire::FAULT).await.map_err(bus)?;
        let live = self.c.read_reg8(b, h, wire::FAULT).await.map_err(bus)?;
        Ok(Status::decode(s, history, live, dpm))
    }
    /// Read and consume IRQ state. A watchdog expiry or cancelled read
    /// invalidates the profile. Deassert CE and reconfigure before use.
    pub async fn status<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        if self.detected.is_none() {
            return Err(Error::Invalid(Invalid::State));
        }
        let before = self.state;
        // A completed REG09 transfer can consume watchdog history even
        // when the adapter never returns its value to this task.
        enter(h, &mut self.state, State::Sampling);
        let result = self.read_status(b, h).await;
        let state = match &result {
            Ok(s) if !s.history.watchdog() && !s.live.watchdog() => before,
            _ => State::Failed,
        };
        enter(h, &mut self.state, state);
        result
    }
    /// Deassert CE first. Disable charging and enter high impedance.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.detected.is_none() {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Configuring);
        self.grant = None;
        let r = self.inhibit(b, h).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        r
    }
}
