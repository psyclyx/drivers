//! Rate conversions and zone arithmetic for a hardware sample window.
use crate::{
    Error, Invalid, Result,
    regs::{SAMPLE_WIN_LIM, THROTTLE_MASK},
};
/// Monitor geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Global interrupt bit.
    pub port: u8,
    /// Hardware timer frequency.
    pub timer_hz: u32,
    /// Bytes per count, power of two.
    pub unit: u32,
    /// Five-bit hardware throttle adjustment.
    pub throttle: u8,
    /// Master ID mask, zero for all traffic.
    pub mask: u32,
    /// Master ID match.
    pub matching: u32,
}

impl Config {
    /// Validate a complete request before programming any registers.
    pub fn plan(self, z: Zones) -> Result<Plan> {
        if self.port >= 32
            || self.timer_hz == 0
            || !self.unit.is_power_of_two()
            || u32::from(self.throttle) > THROTTLE_MASK
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        let ticks = u64::from(z.window_ms) * u64::from(self.timer_hz) / 1000;
        if ticks == 0 || ticks > u64::from(SAMPLE_WIN_LIM) {
            return Err(Error::Invalid(Invalid::Window));
        }
        if z.down > z.up || z.low > z.down || z.up == 0 {
            return Err(Error::Invalid(Invalid::Threshold));
        }
        // linux: mbps_to_count, set_zone_thres. Round once, toward higher bandwidth.
        let threshold = |bps: u64| {
            let bytes = bps
                .checked_mul(u64::from(z.window_ms))
                .ok_or(Error::Invalid(Invalid::Threshold))?;
            let counts = bytes.div_ceil(1000 * u64::from(self.unit));
            if counts > u64::from(u32::MAX / self.unit) {
                return Err(Error::Invalid(Invalid::Threshold));
            }
            Ok(counts as u32)
        };
        Ok(Plan {
            ticks: ticks as u32,
            low: threshold(z.low)?,
            medium: threshold(z.down)?,
            high: threshold(z.up)?,
            counts: u32::from_le_bytes([255, z.down_samples, 255, 1]),
        })
    }
}
/// Hardware sampling policy in bytes per second.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Zones {
    /// Duration of one sample.
    pub window_ms: u16,
    /// Zone zero upper boundary, normally zero.
    pub low: u64,
    /// Zone one upper boundary.
    pub down: u64,
    /// Zone three lower boundary.
    pub up: u64,
    /// Low sample count threshold. Linux allows a raw zero threshold.
    pub down_samples: u8,
}

/// Register values for a sampling policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// Hardware timer ticks.
    pub ticks: u32,
    /// Zone zero upper boundary.
    pub low: u32,
    /// Zone one upper boundary.
    pub medium: u32,
    /// Zone three lower boundary.
    pub high: u32,
    /// Packed zone count thresholds.
    pub counts: u32,
}

/// One snapshot with decoded peak in the highest signalled zone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Interrupt bitmap in bits zero to three.
    pub events: u8,
    /// Per-zone counters.
    pub counts: [u8; 4],
    /// Highest triggered or populated zone.
    pub zone: u8,
    /// Bytes in the peak sampling window.
    pub peak_bytes: u64,
    /// Peak rate over the programmed timer ticks.
    pub peak_bytes_per_second: u64,
}

/// linux: get_zone. Prioritize the highest interrupt over polled counters.
#[inline]
pub const fn highest(events: u8, counts: u32) -> u8 {
    if events & 15 != 0 {
        (events & 15).ilog2() as u8
    } else if counts != 0 {
        (counts.ilog2() / 8) as u8
    } else {
        0
    }
}
/// linux: get_zone_count. A zero maximum is the empty encoding.
#[inline]
pub const fn peak(raw: u32, unit: u32) -> u64 {
    if raw == 0 {
        0
    } else {
        (raw as u64 + 1) * unit as u64
    }
}
