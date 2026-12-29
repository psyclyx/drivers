//! Virtual battery readings exported to the thermal manager.
//! linux: google_battery.c batt_get_filter_temp, batt_vs_tz_get,
//! batt_needs_more_power and batt_vs_hda_tz_get. These are advisory.
//! Retain the uncompensated pack measurement for charge protection.
use super::Adapter;
use crate::{Invalid, Result};

/// Optional five-sample temperature filter for one battery.
/// Supply successful gauge readings in tenths of a degree Celsius.
#[derive(Clone, Copy, Debug)]
pub struct Filter([i16; 5]);
impl Filter {
    /// Seed every slot from the first measurement. Reseed after a reset.
    pub const fn new(first: i16) -> Self {
        Self([first; 5])
    }
    /// Advance once per fresh conversion. Return the middle-three mean
    /// with signed division toward zero, still in tenths of a degree.
    pub fn push(&mut self, next: i16) -> i16 {
        self.0.rotate_right(1);
        self.0[0] = next;
        let (mut lo, mut hi, mut sum) = (next, next, 0i32);
        for value in self.0 {
            lo = lo.min(value);
            hi = hi.max(value);
            sum += i32::from(value);
        }
        mean(sum - i32::from(lo) - i32::from(hi))
    }
}
/// Mean of three readings from their sum, rounded toward zero.
pub(crate) const fn mean(sum: i32) -> i16 {
    (sum / 3) as i16
}

/// Battery temperature corrected for resistive self-heating.
/// Use as thermal telemetry while the source measurements are fresh.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VirtualTemperature(i32);
impl VirtualTemperature {
    /// Supply raw or filtered tenths of a degree Celsius, signed average
    /// microamps and the calibrated millidegrees per ampere squared.
    /// The correction is independent of current direction.
    pub fn new(deci_celsius: i16, average_ua: i64, weight: u16) -> Result<Self> {
        let ua = u128::from(average_ua.unsigned_abs());
        let scaled = (ua * ua)
            .checked_mul(u128::from(weight))
            .ok_or(Invalid::Request)?;
        let correction = u32::try_from(scaled / 1_000_000_000_000).map_err(|_| Invalid::Request)?;
        let temp = (i32::from(deci_celsius) * 100)
            .checked_sub_unsigned(correction)
            .ok_or(Invalid::Request)?;
        Ok(Self(temp))
    }
    /// Estimated temperature in millidegrees Celsius.
    pub const fn millicelsius(self) -> i32 {
        self.0
    }
}
impl thermal::Zones for VirtualTemperature {
    type Id = ();
    fn cached_temperature(&self, (): ()) -> Option<i32> {
        Some(self.0)
    }
}

/// HDA virtual zone. Pass the elected maximum or zero if there are no
/// votes. With a nonzero limit the consumer expects a binary indication.
pub const fn hda(vote: i32, limit: u32) -> i32 {
    if limit == 0 {
        vote
    } else {
        (vote >= 0 && vote.cast_unsigned() >= limit) as i32
    }
}

/// Conditions for reporting additional power demand.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Clear the capacity hold at or below this percent.
    pub low: u8,
    /// Set the hold at or above this percent.
    pub high: u8,
    /// Highest eligible cooling level.
    pub thermal: u32,
    /// Minimum ratio reported by the time-to-full estimator, in percent.
    pub ratio: u32,
}
impl Limits {
    /// Defaults for the optional virtual sensor from google_battery.c.
    pub const LINUX: Self = Self {
        low: 50,
        high: 80,
        thermal: 0,
        ratio: 70,
    };
}

/// Simultaneous charge status and policy observations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// Charger reports active charging.
    pub charging: bool,
    /// Rest charging is disabled for this session.
    pub rest_disabled: bool,
    /// Displayed capacity, in whole percent.
    pub capacity: u8,
    /// Signed current, positive when charging, in microamps.
    pub current_ua: i64,
    /// Battery charge demand in microamps.
    pub demand_ua: u32,
    /// Effective cooling level, absent when there is no vote.
    pub thermal: Option<u32>,
    /// Adapter rating for the current connection.
    pub adapter: Adapter,
    /// Maximum predicted time ratio. None when no estimate is available.
    pub max_ratio: Option<u32>,
}

/// Stateful MDIS more-power indication. This signal never authorizes
/// changing a supply contract or raising a hardware limit.
#[derive(Debug)]
pub struct MorePower {
    limits: Limits,
    hold: bool,
}
impl MorePower {
    /// Create a fresh indication for one battery.
    pub const fn new(limits: Limits) -> Result<Self> {
        if limits.low >= limits.high || limits.high > 100 {
            return Err(crate::Error::Invalid(Invalid::Profile));
        }
        Ok(Self {
            limits,
            hold: false,
        })
    }
    /// Whether the last eligible capacity reading inhibited demand.
    pub const fn held(&self) -> bool {
        self.hold
    }
    /// Update capacity hysteresis only during an eligible charging sample.
    /// Test adapter headroom and time-to-full after updating the latch.
    pub fn update(&mut self, status: Status) -> Result<bool> {
        if status.capacity > 100 {
            return Err(Invalid::Request.into());
        }
        if !status.charging
            || !status.rest_disabled
            || status.demand_ua == 0
            || status.current_ua < i64::from(status.demand_ua / 10)
            || status.thermal.is_some_and(|v| v > self.limits.thermal)
        {
            return Ok(false);
        }
        if status.capacity >= self.limits.high {
            self.hold = true;
        } else if status.capacity <= self.limits.low {
            self.hold = false;
        }
        let available = u64::from(status.adapter.amperage) * 100_000;
        let demand = u64::from(status.demand_ua) * 75 / 100;
        Ok(!self.hold
            && available > demand
            && status.max_ratio.is_some_and(|v| v >= self.limits.ratio))
    }
}
