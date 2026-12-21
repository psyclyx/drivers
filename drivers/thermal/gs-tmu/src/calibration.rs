//! ECT thermal range and PIDTM overlays, gs_tmu_parse_ect.
//! Temperatures in these tables are whole degrees. The zone template
//! owns slot enablement, hysteresis and interrupt routing.
use crate::{Invalid, Result, Trips, pi::Gains};
use ect::{Ect, Pid};

/// Hysteresis for cluster hotplug or rate limiting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Threshold {
    /// Enter at or above this temperature.
    pub on: u8,
    /// Leave below this temperature.
    pub off: u8,
}

impl Threshold {
    /// Construct an ordered hysteresis band.
    pub fn new(on: u32, off: u32) -> Result<Self> {
        if on == 0 || off > on {
            return Err(Invalid::Trip.into());
        }
        Ok(Self {
            on: degree(on)?,
            off: degree(off)?,
        })
    }
    /// Update a latched state with the most recent measurement.
    #[inline]
    #[must_use]
    pub const fn active(self, current: bool, celsius: u8) -> bool {
        celsius >= if current { self.off } else { self.on }
    }
}

/// Temporary clock constraint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limit {
    /// Cap while asserted.
    pub khz: u32,
    /// Temperature latch.
    pub threshold: Threshold,
}

/// One threshold overlay.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Band {
    /// Trip temperature.
    pub celsius: u8,
    /// Rate or FPS ceiling, zero for a PID trip.
    pub maximum: u32,
    /// Software trip field.
    pub software: u32,
}

/// Parsed THERMAL or PIDTM configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Calibration {
    /// Slots in firmware order.
    pub bands: [Option<Band>; 8],
    /// Calibrated PI controls.
    pub gains: Option<Gains>,
    /// CPU removal and return hysteresis.
    pub hotplug: Option<Threshold>,
    /// Optional frequency cap.
    pub limit: Option<Limit>,
}

fn degree(x: u32) -> Result<u8> {
    u8::try_from(x).map_err(|_| Invalid::Trip.into())
}

impl Calibration {
    /// Use the platform trip template without an ECT overlay.
    pub const EMPTY: Self = Self {
        bands: [None; 8],
        gains: None,
        hotplug: None,
        limit: None,
    };

    /// Extract threshold changes and the last transition of the hotplug
    /// flag. The preceding threshold releases the previous limit.
    pub fn ranges(ect: Ect<'_>, name: &str) -> Result<Self> {
        let table = ect.thermal(name).map_err(crate::Fault::Table)?;
        let mut out = Self::EMPTY;
        if !(1..=out.bands.len()).contains(&table.len()) {
            return Err(Invalid::Trip.into());
        }
        let mut previous = 0;
        let mut flags = 0;
        for (slot, range) in out.bands.iter_mut().zip(table) {
            *slot = Some(Band {
                celsius: degree(range.lower)?,
                maximum: range.maximum,
                software: range.trip,
            });
            if flags != range.flags {
                out.hotplug = if range.lower == 0 {
                    None
                } else {
                    Some(Threshold::new(range.lower, previous)?)
                };
                flags = range.flags;
            }
            previous = range.lower;
        }
        Ok(out)
    }

    /// Read PID gains. Unspecified gains retain the platform defaults.
    /// ECT provides the integral limit in Q10. A value of -1 is absent.
    pub fn pid(pid: Pid<'_>, mut gains: Gains) -> Result<Self> {
        let mut out = Self::EMPTY;
        if !(1..=out.bands.len()).contains(&pid.temperatures.len()) {
            return Err(Invalid::Trip.into());
        }
        for (slot, c) in out.bands.iter_mut().zip(pid.temperatures.iter()) {
            *slot = Some(Band {
                celsius: degree(c)?,
                maximum: 0,
                software: 0,
            });
        }
        let word = |name: &str| -> Result<Option<u32>> {
            let mut matches = pid
                .parameters()
                .filter(|(s, _)| s.eq_ignore_ascii_case(name));
            let value = matches.next().map(|(_, v)| v).filter(|&v| v != u32::MAX);
            if matches.next().is_some() {
                return Err(Invalid::Governor.into());
            }
            Ok(value)
        };
        gains.over = word("k_po")?.unwrap_or(gains.over);
        gains.under = word("k_pu")?.unwrap_or(gains.under);
        gains.integral = word("k_i")?.unwrap_or(gains.integral);
        gains.max_q10 = word("i_max")?.unwrap_or(gains.max_q10);
        gains.sustainable = word("p_control_t")?.unwrap_or(gains.sustainable);
        if let Some(value) = word("integral_cutoff")? {
            gains.cutoff = value.cast_signed();
        }
        gains.validate()?;
        out.gains = Some(gains);
        if let (Some(on), Some(off)) = (
            word("hotplug_out_threshold")?,
            word("hotplug_in_threshold")?,
        ) && on != 0
            && off != 0
        {
            out.hotplug = Some(Threshold::new(on, off)?);
        }
        if let Some(khz) = word("limited_frequency")?.filter(|&v| v > 0) {
            let on = word("limited_threshold")?.ok_or(Invalid::Trip)?;
            let off = word("limited_threshold_release")?.ok_or(Invalid::Trip)?;
            out.limit = Some(Limit {
                khz,
                threshold: Threshold::new(on, off)?,
            });
        }
        Ok(out)
    }

    /// Derive rising thresholds from the original slot template. Disabled
    /// slots stay at zero. Apply the signed millidegree offset before
    /// converting to the firmware byte. Never accumulate offsets.
    /// linux: offset_enabled_store and gs_tmu_set_trip_temp.
    pub fn thresholds(&self, base: &Trips, offsets: [i32; 8]) -> Result<[u8; 8]> {
        let mut thresholds = [0; 8];
        for (i, entry) in base.iter().enumerate() {
            if let Some(trip) = entry {
                let c = self.bands[i].map_or(trip.threshold, |b| b.celsius);
                thresholds[i] = adjusted(c, offsets[i])?;
            }
        }
        Ok(thresholds)
    }
    /// Apply calibration and optional junction offsets to a complete
    /// setup, checking each hysteresis width against its rising threshold.
    /// A live [`crate::Zone::retune`] changes only the threshold bytes.
    pub fn trips(&self, base: &Trips, offsets: [i32; 8]) -> Result<Trips> {
        let mut trips = *base;
        for (slot, rise) in trips.iter_mut().zip(self.thresholds(base, offsets)?) {
            if let Some(trip) = slot {
                if trip.hysteresis > rise {
                    return Err(Invalid::Trip.into());
                }
                trip.threshold = rise;
            }
        }
        Ok(trips)
    }
}

pub(crate) fn adjusted(celsius: u8, offset: i32) -> Result<u8> {
    let mc = i64::from(celsius) * 1000 + i64::from(offset);
    if !(0..=255_999).contains(&mc) {
        return Err(Invalid::Trip.into());
    }
    Ok((mc / 1000).cast_unsigned() as u8)
}
