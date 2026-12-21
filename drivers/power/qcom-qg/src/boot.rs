//! PMIC5 initial state of charge.
//!
//! linux: qpnp-qg.c qg_determine_pon_soc for PM7250B. Discard retained
//! data when pack identity or RTC continuity is unknown. The caller
//! reads a qualified S7 sample, then uses the returned percentage to
//! initialize [`Tracker`](crate::soc::Tracker) and the monotonic register.
//! Retry writes with the same estimate after an interrupted transaction.
use crate::{Invalid, Record, Result, Sample, lut::Ocv};
use core::time::Duration;
use hw::time::s;

/// Acceptance rules for a prior shutdown record.
#[derive(Debug, Clone, Copy)]
pub struct Retention {
    /// Maximum elapsed time since shutdown.
    pub age: Duration,
    /// Maximum temperature change if either reading is below freezing.
    pub cold_delta_mc: u32,
    /// Optional maximum discrepancy from S7 in percentage points.
    pub difference: Option<u8>,
}
impl Retention {
    /// DEFAULT_SHUTDOWN_SOC_SECS and DEFAULT_SHUTDOWN_TEMP_DIFF.
    pub const LINUX: Self = Self {
        age: s(360),
        cold_delta_mc: 6000,
        difference: None,
    };

    fn accepts(self, record: Record, now: u32, temp_mc: i32, power_on: u8) -> bool {
        let limit = u32::try_from(self.age.as_secs()).unwrap_or(u32::MAX);
        let saved = i32::from(record.temperature);
        let current = temp_mc / 100;
        record.percent <= 100
            && record.recent(now, limit)
            && ((saved >= 0 && current >= 0) || saved.abs_diff(current) <= self.cold_delta_mc / 100)
            && self
                .difference
                .is_none_or(|max| power_on.abs_diff(record.percent) <= max)
    }
}

/// Characterization of the attached battery. Both tables must
/// describe this pack and the same revision.
#[derive(Debug, Clone, Copy)]
pub struct Limits<'a> {
    /// Charging V1 table used at the maximum charge voltage.
    pub charging: Ocv<'a>,
    /// Discharging V2 table used for S7 and the cutoff voltage.
    pub discharging: Ocv<'a>,
    /// Approved charging voltage in microvolts.
    pub float_uv: u32,
    /// System cutoff in microvolts.
    pub cutoff_uv: u32,
    /// Shutdown record checks.
    pub retention: Retention,
}

/// Source of a boot estimate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// Accepted a retained value for this battery.
    Shutdown,
    /// Calculated from S7.
    PowerOn,
}

/// Initial report, also suitable for the SOC and OCV fields of a new
/// shutdown record. Obtain fresh temperature, current and RTC time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Estimate {
    /// Selected origin.
    pub source: Source,
    /// Monotonic gauge percentage.
    pub percent: u8,
    /// Associated open-circuit voltage in microvolts.
    pub voltage_uv: u32,
}

fn normalize(level: u8, cutoff: u8, full: u8) -> u8 {
    let full = full.min(99);
    if cutoff >= full || level <= cutoff {
        return level;
    }
    let numerator = u16::from(level - cutoff) * 100;
    numerator.div_ceil(u16::from(full - cutoff)).min(100) as u8
}

impl Limits<'_> {
    /// Supply a shutdown record and current RTC seconds together if
    /// both are valid. A stale record or RTC rollback falls back to S7.
    pub fn estimate(
        self,
        s7: Sample,
        temperature_mc: i32,
        shutdown: Option<(Record, u32)>,
    ) -> Result<Estimate> {
        if self.cutoff_uv == 0 || self.cutoff_uv >= self.float_uv || s7.voltage_uv == 0 {
            return Err(Invalid::Voltage.into());
        }
        if self.retention.difference.is_some_and(|d| d > 100) {
            return Err(Invalid::Soc.into());
        }
        let discharge = |uv| self.discharging.percent(temperature_mc, uv);
        if let Some((r, now)) = shutdown
            && self
                .retention
                .accepts(r, now, temperature_mc, discharge(s7.voltage_uv))
        {
            return Ok(Estimate {
                source: Source::Shutdown,
                percent: r.percent,
                voltage_uv: r.ocv,
            });
        }
        let voltage_uv = s7.voltage_uv.clamp(2_000_000, 5_000_000);
        let full = self.charging.percent(temperature_mc, self.float_uv);
        let percent = normalize(discharge(voltage_uv), discharge(self.cutoff_uv), full);
        Ok(Estimate {
            source: Source::PowerOn,
            percent,
            voltage_uv,
        })
    }
}

#[cfg(kani)]
mod proofs {
    #[kani::proof]
    fn boot_percentage() {
        let level: u8 = kani::any();
        kani::assume(level <= 100);
        let cutoff: u8 = kani::any();
        let full: u8 = kani::any();
        let scaled = super::normalize(level, cutoff, full);
        assert!(scaled <= 100);
        if level <= cutoff || full.min(99) <= cutoff {
            assert_eq!(scaled, level);
        } else if level >= full.min(99) {
            assert_eq!(scaled, 100);
        }
    }
}
