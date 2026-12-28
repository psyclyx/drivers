//! Caller limits and the decision to stop. Every unknown reading stops.
use crate::{Error, Invalid, Result};

/// Reason to stop charging.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trip {
    /// Battery voltage above the limit.
    BatteryVoltage,
    /// Battery current above the limit, in either direction.
    BatteryCurrent,
    /// Battery hotter than the window.
    Hot,
    /// Battery colder than the window.
    Cold,
    /// Battery reading missing, implausible or not answered in time.
    Telemetry,
    /// Adapter output above the limit or the setpoint margin.
    SourceVoltage,
    /// Adapter current above the limit or the setpoint margin.
    SourceCurrent,
    /// Adapter reports its connector or converter above the limit.
    SourceTemperature,
    /// Adapter reading missing or not answered in time.
    Source,
    /// Supervision came later than the configured interval.
    Late,
    /// USB was unplugged.
    Unplugged,
    /// Firmware notification that ends charging.
    Notified(u8),
    /// A setpoint or path write failed.
    Command,
}
/// Highest voltage a caller may allow for one cell. The vendor uses the same
/// 5 V to divide a pack voltage, `BATT_VOL_MAX_MV`. A charge
/// limit for two or more cells in series is above it, so it cannot pass for
/// a cell limit.
pub const MAX_CELL_UV: u32 = 5_000_000;
/// Voltage limit of one cell. The firmware reports the highest cell, not the
/// pack: `oplus_chg_pps.c` and `oplus_chg_ufcs.c` multiply the reading by the
/// cell count to get the pack, and `oplus_chg_comm.c` compares it directly
/// with float voltages near 4.5 V.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct CellVoltage(u32);
impl CellVoltage {
    /// Limit per cell in uV.
    pub const fn cell(uv: u32) -> Result<Self> {
        if uv == 0 || uv > MAX_CELL_UV {
            return Err(Error::Invalid(Invalid::CellVoltage(uv)));
        }
        Ok(Self(uv))
    }
    /// Limit of a pack in uV with its cells in series.
    pub const fn pack(uv: u32, cells: u32) -> Result<Self> {
        match uv.checked_div(cells) {
            Some(cell) => Self::cell(cell),
            None => Err(Error::Invalid(Invalid::Limits)),
        }
    }
    /// Limit per cell in uV.
    pub const fn uv(self) -> u32 {
        self.0
    }
}
/// Battery reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Telemetry {
    /// Highest cell voltage in uV.
    pub cell_uv: u32,
    /// Current in uA. The sign convention belongs to the firmware.
    pub ua: i32,
    /// Temperature in 0.01 degrees Celsius.
    pub temperature: i32,
}
/// Battery limits, normally the most restrictive row of the caller's
/// charge curve that still applies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Protection {
    /// Highest cell voltage.
    pub max_cell: CellVoltage,
    /// Highest battery current magnitude in uA.
    pub max_ua: u32,
    /// Coldest allowed battery in 0.01 degrees Celsius.
    pub min_temperature: i32,
    /// Hottest allowed battery in 0.01 degrees Celsius.
    pub max_temperature: i32,
}
/// GAUGE_INVALID_TEMP in 0.01 degrees. The gauge lost its sensor.
pub(crate) const NO_SENSOR: i32 = -4000;
/// Above any reading of a working battery sensor.
const HOTTEST: i32 = 15_000;
impl Protection {
    /// Reject limits that could never trip or never allow charging.
    pub fn validate(self) -> Result<Self> {
        let window = NO_SENSOR < self.min_temperature
            && self.min_temperature < self.max_temperature
            && self.max_temperature < HOTTEST;
        if self.max_ua == 0 || !window {
            return Err(Error::Invalid(Invalid::Limits));
        }
        Ok(self)
    }
    /// Compare a reading with the limits.
    pub const fn check(&self, t: Telemetry) -> core::result::Result<(), Trip> {
        if t.cell_uv == 0 || t.temperature <= NO_SENSOR || t.temperature >= HOTTEST {
            return Err(Trip::Telemetry);
        }
        if t.cell_uv > self.max_cell.uv() {
            return Err(Trip::BatteryVoltage);
        }
        if t.ua.unsigned_abs() > self.max_ua {
            return Err(Trip::BatteryCurrent);
        }
        if t.temperature > self.max_temperature {
            return Err(Trip::Hot);
        }
        if t.temperature < self.min_temperature {
            return Err(Trip::Cold);
        }
        Ok(())
    }
}
