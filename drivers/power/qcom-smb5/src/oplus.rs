//! Optional Oplus battery management for SMB5.
//!
//! linux: drivers/power/oplus/oplus_charger.c, oplus_chg_update_work.
//! One [`Session`] per attachment. Feed fresh gauge and VBUS samples
//! every [`INTERVAL`] and stop on stale data or loss of permission.
//! Model-specific pack tables, source negotiation, authentication and
//! interrupt scheduling belong to the caller. A vote can only reduce
//! the supplied power budget. Hardware cutoffs remain in force.
//!
//! Take a [`Target`] to [`Target::plan`] for a JEITA plan, or use
//! [`Session::dedicated`] for an already qualified DCP input. PD and QC
//! remain owned by their respective protocol drivers. A parallel request
//! requires a separate allocation and a live secondary grant.
mod charge;
mod profile;
mod temperature;
mod worker;
use crate::{Charger, Invalid, Result, feedback::Feedback};
use charger::{Load, Pack};
use core::time::Duration;
use hw::{Instant, time::s};
pub use profile::{Band, Current, Display, Parallel, Phase, Profile, Rates, Zone};

/// linux: OPLUS_CHG_UPDATE_INTERVAL_SEC.
pub const INTERVAL: Duration = s(5);

/// Current source type after successful negotiation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// BC1.2 downstream port.
    Bc(Charger),
    /// Live explicit USB power delivery contract.
    Pd,
    /// Qualified high-voltage QC source.
    Qc,
}
/// Host activity and pack protection votes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Activity {
    /// Display is lit.
    pub display: bool,
    /// A camera is streaming.
    pub camera: bool,
    /// A call is active.
    pub call: bool,
    /// Block recharge after reaching full.
    pub inhibit_recharge: bool,
}
impl Activity {
    /// No additional restrictions.
    pub const IDLE: Self = Self {
        display: false,
        camera: false,
        call: false,
        inhibit_recharge: false,
    };
}

/// Fresh inputs for one scheduled observation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Observation {
    /// Monotonic completion time of the measurements.
    pub at: Instant,
    /// Calibrated cell measurements.
    pub pack: Pack,
    /// Measured source voltage in microvolts.
    pub vbus_uv: u32,
    /// Total negotiated input and authorized pack ceilings. Use
    /// `None` to withhold charging permission, e.g. failed pack checks.
    pub authorized: Option<Load>,
    /// Live workload and external protections.
    pub activity: Activity,
}

/// Reason to inhibit charging immediately.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// Pack absent or missing gauge voltage.
    Removed,
    /// Pack is below the chargeable range.
    Cold,
    /// Pack is above the chargeable range.
    Hot,
    /// Pack overvoltage, latched until detach.
    Battery,
    /// Missing VBUS or confirmed high input voltage.
    Supply,
    /// Maximum charging duration exceeded, latched until detach.
    Timeout,
    /// No authorized pack or source budget.
    Permission,
}
/// Aggregate request. It cannot activate a switch, change a protocol or
/// enable another charger.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Target {
    load: Load,
    source: Source,
    at: Instant,
    parallel: bool,
    until: Instant,
}
impl Target {
    /// Source from which the limits were derived.
    pub const fn source(self) -> Source {
        self.source
    }
    /// Check the measurement time and deadline on the same clock.
    pub fn valid_at(self, now: Instant) -> bool {
        self.at <= now && now < self.until
    }
    /// Total power path limits. Subtract a secondary reservation before
    /// using the remaining share for the primary.
    pub const fn load(self) -> Load {
        self.load
    }
    /// Request a parallel buck while all other checks remain valid.
    pub const fn parallel(self) -> bool {
        self.parallel
    }
    /// Time at which the next observation is required.
    pub const fn expires(self) -> Instant {
        self.until
    }
}
/// Result of one worker pass.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decision {
    /// Inhibit charging and reassess the source and battery.
    Stop(Stop),
    /// Disable charging until the recharge condition is satisfied.
    Full,
    /// Apply these limits under the existing electrical authorization.
    Charge(Target),
}

/// Per-attachment state. Retain it across a temporary inhibit or a
/// renegotiation. Discard only on a confirmed physical detach.
pub struct Session<'p> {
    profile: &'p Profile,
    temperature: temperature::Temperature,
    charge: charge::Charge,
    start: Instant,
    last: Option<Instant>,
    zone: Option<Zone>,
    phase: Option<usize>,
    high_samples: u8,
    over_input: bool,
    latched: Option<Stop>,
}
impl<'p> Session<'p> {
    /// Start a new attachment with a validated profile.
    pub fn new(profile: &'p Profile, at: Instant) -> Result<Self> {
        profile.validate()?;
        Ok(Self {
            profile,
            temperature: temperature::Temperature::NEW,
            charge: charge::Charge::NEW,
            start: at,
            last: None,
            zone: None,
            phase: None,
            high_samples: 0,
            over_input: false,
            latched: None,
        })
    }
    /// Active thermal interval of the last observation.
    pub const fn zone(&self) -> Option<Zone> {
        self.zone
    }
    /// One-based phase in the normal interval.
    pub fn phase(&self) -> Option<u8> {
        self.phase.map(|i| i as u8 + 1)
    }
    /// Current reduction due to high pack voltage.
    pub fn reduced(&self) -> bool {
        self.charge.high()
    }
    /// Next observation deadline, or the attachment time for the first.
    pub fn deadline(&self) -> Instant {
        self.last.map_or(self.start, |v| v.saturating_add(INTERVAL))
    }
}

impl Session<'_> {
    fn inhibit(&mut self, reason: Stop) -> Decision {
        self.charge.clear_counts();
        Decision::Stop(reason)
    }

    fn protection(&mut self, sample: &Observation) -> Option<Stop> {
        let profile = self.profile;
        if sample.pack.voltage_uv / 1000 >= u32::from(profile.battery_max_mv) {
            self.latched = Some(Stop::Battery);
        }
        if self.latched.is_none()
            && !self.charge.full()
            && sample.at.since(self.start) >= profile.max_time
        {
            self.latched = Some(Stop::Timeout);
        }

        let mv = sample.vbus_uv / 1000;
        if mv > u32::from(profile.supply_max_mv) {
            self.high_samples = self.high_samples.saturating_add(1);
            if self.high_samples >= 2 {
                self.over_input = true;
            }
        } else if mv <= u32::from(profile.supply_recover_mv) {
            self.over_input = false;
            self.high_samples = 0;
        }
        if self.latched.is_some() {
            return self.latched;
        }
        if sample.pack.voltage_uv == 0 {
            return Some(Stop::Removed);
        }
        if self.over_input || mv == 0 {
            return Some(Stop::Supply);
        }
        None
    }

    /// Advance by one fresh sample. A duplicate, premature or reversed
    /// timestamp leaves the counters untouched. Missed periods do not
    /// count as samples. Never infer attachment from a gauge reading.
    pub fn update(
        &mut self,
        sample: Observation,
        source: Source,
        feedback: Feedback,
    ) -> Result<Decision> {
        let next = self.deadline();
        if sample.at < next || self.last.is_some_and(|at| at >= sample.at) {
            return Err(Invalid::State.into());
        }
        if sample.at.since(next) >= INTERVAL {
            self.charge.clear_counts();
            self.temperature.clear_counts();
        }
        self.last = Some(sample.at);
        let profile = self.profile;
        let temp = sample.pack.temperature_mc;
        let screen = profile.display.map(|d| self.temperature.display(d, temp));
        let band = self.temperature.sample(profile, temp);
        let zone = band.ok().map(|v| v.0);
        if self.zone != zone {
            self.charge.transition();
            self.zone = zone;
        }
        self.phase = band.ok().and_then(|v| v.1);
        if let Some(stop) = self.protection(&sample) {
            return Ok(self.inhibit(stop));
        }
        let zone = match band {
            Ok((z, _)) => z,
            Err(stop) => return Ok(self.inhibit(stop)),
        };
        let Some((rates, mut input)) = profile.rates(source) else {
            return Ok(self.inhibit(Stop::Permission));
        };
        let Some(load) = sample.authorized else {
            return Ok(self.inhibit(Stop::Permission));
        };

        let idx = zone as usize;
        let config = profile.bands[idx];
        self.charge
            .voltage(profile, config, sample.pack.voltage_uv / 1000);
        let was_full = self.charge.full();
        self.charge
            .termination(profile, zone, &sample, feedback.done);
        if self.charge.full() {
            return Ok(Decision::Full);
        }
        if was_full {
            self.start = sample.at;
        }

        let rate = match (&profile.phases, self.phase) {
            (Some(phases), Some(i)) => phases[i].current,
            _ => rates.charge[idx],
        };
        let mut charge = rate
            .select(self.charge.high())
            .min(rates.charge[idx].select(self.charge.high()));
        if sample.activity.display
            && let (Some(display), Some(ma)) = (profile.display, screen)
        {
            if zone == Zone::Warm || self.temperature.last_phase_hot() {
                charge = charge.min(display.warm_charge_ma);
            }
            if profile.parallel.is_none() || sample.vbus_uv / 1000 > 7500 {
                input = input.min(ma);
            }
        }
        if sample.activity.camera
            && let Some(ma) = profile.camera_ma
        {
            input = input.min(ma);
        }
        if sample.activity.call
            && let Some(ma) = profile.call_ma
        {
            input = input.min(ma);
        }

        let Some(permitted) = limit(
            load,
            charge,
            input,
            config.float_mv,
            self.charge.reduction_mv(),
        ) else {
            return Ok(self.inhibit(Stop::Permission));
        };
        let parallel = self.charge.split(
            profile,
            &sample,
            source,
            feedback,
            (permitted.charge_ua / 1000) as u16,
        );
        Ok(Decision::Charge(Target {
            load: permitted,
            source,
            at: sample.at,
            parallel,
            until: self.deadline(),
        }))
    }
}

fn limit(load: Load, charge: u16, input: u16, float_mv: u16, reduction_mv: u16) -> Option<Load> {
    let retained = Load {
        charge_ua: load.charge_ua.min(u32::from(charge) * 1000),
        input_ua: load.input_ua.min(u32::from(input) * 1000),
        float_uv: load
            .float_uv
            .min(u32::from(float_mv) * 1000)
            .saturating_sub(u32::from(reduction_mv) * 1000),
    };
    (retained.charge_ua >= 50_000 && retained.input_ua >= 50_000 && retained.float_uv >= 3_600_000)
        .then_some(retained)
}
#[cfg(kani)]
#[kani::proof]
fn ceilings() {
    let load = Load {
        charge_ua: kani::any(),
        input_ua: kani::any(),
        float_uv: kani::any(),
    };
    let charge = kani::any();
    let input = kani::any();
    let mv = kani::any();
    let drop = kani::any();
    if let Some(retained) = limit(load, charge, input, mv, drop) {
        assert!(retained.charge_ua <= load.charge_ua && retained.input_ua <= load.input_ua);
        assert!(retained.float_uv <= load.float_uv);
        assert!(retained.charge_ua <= u32::from(charge) * 1000);
        assert!(retained.input_ua <= u32::from(input) * 1000);
        assert!(retained.float_uv >= 3_600_000);
        assert!(retained.float_uv + u32::from(drop) * 1000 <= u32::from(mv) * 1000);
        assert!(u16::try_from(retained.charge_ua / 1000).is_ok());
    }
}
