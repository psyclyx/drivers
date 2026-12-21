//! Calibration and limits for the Oplus SMB5 charging algorithm.
//! linux: oplus_chg_parse_charger_dt, oplus_chg_parse_charger_dt_*.
use super::Source;
use crate::{Charger, Invalid, Result};
use core::time::Duration;

/// Thermal band, ordered by increasing pack temperature.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Zone {
    /// Lowest chargeable interval.
    Cold,
    /// Next to cold.
    LittleCold,
    /// Cool interval.
    Cool,
    /// Next to normal.
    LittleCool,
    /// Normal operation, optionally divided into six phases.
    Normal,
    /// Highest chargeable interval.
    Warm,
}
impl Zone {
    pub(super) const ALL: [Self; 6] = [
        Self::Cold,
        Self::LittleCold,
        Self::Cool,
        Self::LittleCool,
        Self::Normal,
        Self::Warm,
    ];
}

/// Voltage settings at a lower temperature boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Band {
    /// Inclusive lower threshold in millidegrees Celsius.
    pub start_mc: i32,
    /// Pack voltage target before PMIC quantization.
    pub float_mv: u16,
    /// Voltage above which taper current can establish full charge.
    pub full_mv: u16,
    /// Sustained readings at or above this voltage reduce the target.
    pub over_mv: u16,
}

/// Fast charge currents on either side of the pack voltage hysteresis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Current {
    /// Current before the high voltage threshold.
    pub initial_ma: u16,
    /// Current after three high readings.
    pub reduced_ma: u16,
}
impl Current {
    /// A band without voltage-dependent current switching.
    pub const fn fixed(ma: u16) -> Self {
        Self {
            initial_ma: ma,
            reduced_ma: ma,
        }
    }
    pub(super) const fn select(self, high: bool) -> u16 {
        if high {
            self.reduced_ma
        } else {
            self.initial_ma
        }
    }
    fn valid(self) -> bool {
        self.reduced_ma >= 50 && self.reduced_ma <= self.initial_ma
    }
}

/// Within-normal subdivision used with a split charger.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Phase {
    /// Inclusive lower threshold in millidegrees Celsius.
    pub start_mc: i32,
    /// Pack charge current for this phase.
    pub current: Current,
}
/// Input and pack ceilings for one source type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rates {
    /// Input across all chargers.
    pub input_ma: u16,
    /// Battery current by [`Zone`], cold first.
    pub charge: [Current; 6],
}
impl Rates {
    fn valid(&self) -> bool {
        self.input_ma >= 50 && self.charge.iter().all(|v| v.valid())
    }
}
/// Display-on constraints. Thresholds use the pack thermistor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Display {
    /// Warm and high thresholds in millidegrees Celsius.
    pub trips_mc: [i32; 2],
    /// Allowed supply current for normal, warm and high display states.
    pub input_ma: [u16; 3],
    /// Battery current cap in warm or the last normal phase.
    pub warm_charge_ma: u16,
}
/// Debounced parallel buck request thresholds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Parallel {
    /// Enter above this measured charging current.
    pub enable_ma: u16,
    /// Exit below this measured charging current.
    pub disable_ma: u16,
}

/// Calibration provided by the battery, charger and thermal integration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    /// Pack absence below or at this temperature.
    pub removed_mc: i32,
    /// Six ascending bands from [`Zone::Cold`] to [`Zone::Warm`].
    pub bands: [Band; 6],
    /// Upper inclusive limit of the warm interval.
    pub hot_mc: i32,
    /// Subdivide normal operation, if supported.
    pub phases: Option<[Phase; 6]>,
    /// BC1.2 settings. Input applies to DCP only.
    pub bc: Rates,
    /// SDP input ceiling. Enumeration permission is separate.
    pub usb_ma: u16,
    /// CDP input ceiling.
    pub cdp_ma: u16,
    /// Negotiated PD settings, if authorized.
    pub pd: Option<Rates>,
    /// Negotiated QC settings, if authorized.
    pub qc: Option<Rates>,
    /// Optional display thermal caps.
    pub display: Option<Display>,
    /// Additional input cap while a camera is active.
    pub camera_ma: Option<u16>,
    /// Additional input cap while in a call.
    pub call_ma: Option<u16>,
    /// Parallel charger thresholds.
    pub parallel: Option<Parallel>,
    /// Full detection taper current in mA.
    pub termination_ma: u16,
    /// Hardware full detection margin above float, normal then other.
    pub full_margin_mv: [u16; 2],
    /// Step size for overvoltage correction.
    pub step_mv: u16,
    /// Drop below target to request recharge outside cold bands.
    pub recharge_mv: u16,
    /// Absolute pack cutoff. Latched for the session.
    pub battery_max_mv: u16,
    /// Upper input threshold, subject to two-sample confirmation.
    pub supply_max_mv: u16,
    /// Voltage at which the input fault clears.
    pub supply_recover_mv: u16,
    /// Maximum elapsed charging session.
    pub max_time: Duration,
}
impl Profile {
    /// Check the calibration as a unit, independently of the current
    /// PMIC budget or the source agreement.
    pub fn validate(&self) -> Result<()> {
        if self.removed_mc >= self.bands[0].start_mc
            || self.hot_mc <= self.bands[5].start_mc
            || self.max_time.is_zero()
            || self.supply_recover_mv == 0
            || self.supply_recover_mv >= self.supply_max_mv
            || self.termination_ma == 0
            || self.step_mv == 0
            || self.recharge_mv == 0
            || self
                .bands
                .windows(2)
                .any(|p| p[0].start_mc >= p[1].start_mc)
        {
            return Err(Invalid::Range.into());
        }
        for band in self.bands {
            if !(3600..=4790).contains(&band.float_mv)
                || band.full_mv == 0
                || band.full_mv > band.float_mv
                || band.over_mv < band.float_mv
                || band.over_mv >= self.battery_max_mv
                || self.recharge_mv >= band.float_mv
                || self
                    .full_margin_mv
                    .iter()
                    .any(|&v| band.float_mv.saturating_add(v) >= self.battery_max_mv)
            {
                return Err(Invalid::Range.into());
            }
        }
        if let Some(p) = &self.phases
            && (p[0].start_mc != self.bands[Zone::Normal as usize].start_mc
                || p[5].start_mc >= self.bands[Zone::Warm as usize].start_mc
                || !p.iter().all(|v| v.current.valid())
                || p.windows(2).any(|p| p[0].start_mc >= p[1].start_mc))
        {
            return Err(Invalid::Range.into());
        }
        if !self.bc.valid()
            || self.usb_ma < 50
            || self.cdp_ma < 50
            || self.pd.iter().chain(&self.qc).any(|r| !r.valid())
            || self
                .camera_ma
                .iter()
                .chain(&self.call_ma)
                .any(|&ma| ma < 50)
            || self
                .parallel
                .is_some_and(|v| v.enable_ma <= v.disable_ma || v.disable_ma == 0)
        {
            return Err(Invalid::Limit.into());
        }
        if let Some(d) = self.display
            && (d.trips_mc[0] >= d.trips_mc[1]
                || d.warm_charge_ma < 50
                || d.input_ma[2] < 50
                || d.input_ma.windows(2).any(|a| a[0] < a[1]))
        {
            return Err(Invalid::Range.into());
        }
        Ok(())
    }
    pub(super) fn rates(&self, source: Source) -> Option<(&Rates, u16)> {
        let rates = match source {
            Source::Bc(_) => &self.bc,
            Source::Pd => self.pd.as_ref()?,
            Source::Qc => self.qc.as_ref()?,
        };
        let ma = match source {
            Source::Bc(Charger::Sdp) => self.usb_ma,
            Source::Bc(Charger::Cdp) => self.cdp_ma,
            _ => rates.input_ma,
        };
        Some((rates, ma))
    }
}
