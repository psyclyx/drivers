//! Thermal zones fed by modem temperature reports.
//!
//! ## Layers
//!
//! [`Report`] represents the three fields accepted by Linux's cp_temp
//! endpoint. [`Controller`] implements [`thermal::Zones`]. [`Update`]
//! tells the host when to enable a zone or trigger a thermal update.
//!
//! ## Who owns what
//!
//! The host supplies reports from its modem service, registers thermal
//! zones and runs policy. This driver stores the last valid sample for
//! each configured ID. There is no direct sensor or MMIO access.
//!
//! ## Concurrency contract
//!
//! Serialize reports, invalidations and removal. Process each [`Update`]
//! before applying the next report. [`Controller::temperature`] only
//! reads the local cache. Invalidate stale samples at the data source's
//! deadline or when the modem connection is lost.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`], [`Controller::start`] | cp_thermal_zone_probe |
//! | publish | [`Controller::report`] | cp_temp_store |
//! | sample | [`Controller::temperature`] | cp_sensor_get_temp |
//! | stop | [`Controller::stop`] | cp_thermal_zone_remove |
//!
//! ## Wiring it into a kernel
//!
//! Start with registered zones disabled. Publish a report before
//! enabling or notifying the corresponding zone. On modem disconnect
//! disable the zones indicated by [`Controller::stop`].
//!
//! linux: `radio/samsung/s5400/cp_thermal_zone.c`.
#![no_std]
#![forbid(unsafe_code)]
use hw::{Diag, lifecycle::enter};
use thermal::Zones;
#[cfg(kani)]
mod proofs;
/// Device name.
pub const DEVICE: &str = "cp-thermal";
/// MAX_CP_TEMP_SENSOR.
pub const MAX_SENSORS: u8 = 9;

hw::errors! {
    /// Invalid host input.
    pub enum Invalid{
        /// Zero or too many configured sensors.
        Count(u8)=>"CP thermal sensor count {}",
        /// A zone outside the configured set was registered.
        Registration(u16)=>"CP thermal registration mask {:#x}",
        /// Malformed input record.
        Record=>"CP thermal report",
        /// Unknown sensor.
        Sensor(u8)=>"CP thermal sensor {}",
        /// Controller is stopped or already running.
        State=>"CP thermal state",
    }
}
/// Source parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Number of sensor IDs accepted from the modem.
    pub sensors: u8,
    /// Mask of successfully registered host zones.
    pub registered: u16,
}
impl Config {
    /// Use all configured sensors as thermal zones.
    pub fn all(sensors: u8) -> Result<Self> {
        if !(1..=MAX_SENSORS).contains(&sensors) {
            return Err(Invalid::Count(sensors).into());
        }
        Ok(Self {
            sensors,
            registered: (1 << sensors) - 1,
        })
    }
    /// Check for out-of-range registrations.
    pub fn validate(self) -> Result<()> {
        let allowed = Self::all(self.sensors)?.registered;
        if self.registered & !allowed != 0 {
            return Err(Invalid::Registration(self.registered).into());
        }
        Ok(())
    }
}
/// Caller-supplied measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// Zero-based modem zone ID.
    pub sensor: u8,
    /// Request an immediate thermal policy evaluation.
    pub trigger: bool,
    /// Signed millidegrees Celsius.
    pub milli_celsius: i32,
}
impl Report {
    /// Parse a single Linux `cp_temp` write. Accept three decimal
    /// fields separated by ASCII whitespace. A nonzero trigger requests
    /// notification. Reject extra fields and integer overflow.
    pub fn parse(record: &str) -> Result<Self> {
        let mut fields = record.split_ascii_whitespace();
        let mut next = || {
            fields
                .next()
                .and_then(|s| s.parse::<i32>().ok())
                .ok_or(Invalid::Record)
        };
        let sensor = u8::try_from(next()?).map_err(|_| Invalid::Record)?;
        let trigger = next()? != 0;
        let milli_celsius = next()?;
        if fields.next().is_some() {
            return Err(Invalid::Record.into());
        }
        Ok(Self {
            sensor,
            trigger,
            milli_celsius,
        })
    }
}
/// Host actions in order. Both flags are false for an unregistered
/// zone. A notification can be requested even when the value repeats.
#[must_use]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Update {
    /// Accepted measurement.
    pub report: Report,
    /// Enable this zone before triggering.
    pub enable: bool,
    /// Run a thermal policy update.
    pub notify: bool,
}
/// Report ownership.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No feed attached.
    New,
    /// Reports accepted.
    Running,
    /// All values invalidated.
    Stopped,
}
hw::staged! {State{New=>Attached,Running=>Running,Stopped=>Stopped}}
/// Bounded temperature cache. No bus, clock or interrupt state.
#[must_use]
pub struct Controller {
    cfg: Config,
    state: State,
    valid: u16,
    values: [i32; MAX_SENSORS as usize],
}
impl Controller {
    /// Check the registration map without starting the feed.
    pub fn new(cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            state: State::New,
            valid: 0,
            values: [0; MAX_SENSORS as usize],
        })
    }
    /// Registration parameters.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Current feed state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Begin accepting reports with all measurements invalid.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    fn bit(&self, sensor: u8) -> Result<u16> {
        if sensor >= self.cfg.sensors {
            return Err(Invalid::Sensor(sensor).into());
        }
        Ok(1 << sensor)
    }
    /// Store the value before returning the zone actions.
    pub fn report(&mut self, report: Report) -> Result<Update> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let bit = self.bit(report.sensor)?;
        let bound = self.cfg.registered & bit != 0;
        let enable = bound && self.valid & bit == 0;
        self.values[usize::from(report.sensor)] = report.milli_celsius;
        self.valid |= bit;
        Ok(Update {
            report,
            enable,
            notify: bound && report.trigger,
        })
    }
    /// Last measurement, if valid. Unregistered sensor values are
    /// retained for callers that do not use host thermal zones.
    pub fn temperature(&self, sensor: u8) -> Result<Option<i32>> {
        let bit = self.bit(sensor)?;
        Ok((self.valid & bit != 0).then(|| self.values[usize::from(sensor)]))
    }
    /// Mask of registered zones with valid readings.
    pub const fn enabled(&self) -> u16 {
        self.valid & self.cfg.registered
    }
    /// Invalidate one stale sample. Returns whether to disable its zone.
    pub fn invalidate(&mut self, sensor: u8) -> Result<bool> {
        let bit = self.bit(sensor)?;
        let disable = self.enabled() & bit != 0;
        self.valid &= !bit;
        Ok(disable)
    }
    /// Stop accepting reports and return the mask of zones to disable.
    #[must_use]
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> u16 {
        let disable = self.enabled();
        self.valid = 0;
        enter(h, &mut self.state, State::Stopped);
        disable
    }
}
impl Zones for Controller {
    type Id = u8;
    fn cached_temperature(&self, id: u8) -> Option<i32> {
        self.temperature(id).ok().flatten()
    }
}
