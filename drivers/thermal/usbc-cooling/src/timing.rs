//! Hysteresis and timestamp arithmetic. linux: usb_cdev_work and resume_usb.
use crate::{Error, Fault, Invalid, Result};
use core::time::Duration;
use hw::Instant;
use thermal::Zones;

/// Current thermal vote.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Demand {
    /// Temperature reached the trip point or the host requested isolation.
    Hot,
    /// Thermal hysteresis has cleared. Unplug qualification may proceed.
    Cool,
    /// Missing or expired reading. Keep the connector isolated.
    Unavailable,
}
impl Demand {
    /// True for any condition that prohibits even unloaded detection.
    pub const fn blocked(self) -> bool {
        !matches!(self, Self::Cool)
    }
}
/// Optional thermostat. Values are in millidegrees Celsius.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trip {
    high: i32,
    low: i32,
}
impl Trip {
    /// Require distinct trip and release values, including for negative ranges.
    pub fn new(high: i32, low: i32) -> Result<Self> {
        if high <= low {
            return Err(Invalid::Trip.into());
        }
        Ok(Self { high, low })
    }
    /// Keep the last vote inside the hysteresis band. A stale reading
    /// requires a new sample at or below the release threshold.
    pub const fn classify(self, sample: Option<i32>, last: Demand) -> Demand {
        match sample {
            None => Demand::Unavailable,
            Some(v) if v >= self.high => Demand::Hot,
            Some(v) if v <= self.low => Demand::Cool,
            Some(_) => last,
        }
    }
    /// Read a cached zone. No I/O is performed.
    pub fn read<Z: Zones + ?Sized>(self, zones: &Z, id: Z::Id, last: Demand) -> Demand {
        self.classify(zones.cached_temperature(id), last)
    }
}
/// Caller-supplied alarm intervals. linux: get_dts_vars.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Intervals {
    /// Time isolated between consecutive detection attempts.
    pub poll: Duration,
    /// Minimum continuously unplugged interval, exclusive.
    pub unplug: Duration,
    /// Settling time before a negative connection indication is valid.
    pub connected: Duration,
}
impl Intervals {
    pub(crate) fn validate(self) -> Result<()> {
        if [self.poll, self.unplug, self.connected]
            .iter()
            .any(|d| d.is_zero() || d.as_nanos() > u128::from(u64::MAX))
        {
            return Err(Invalid::Intervals.into());
        }
        Ok(())
    }
}
/// Last completed hot episode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stats {
    /// Duration from an observed connection to the first trip.
    pub to_trip: Option<Duration>,
    /// From trip to the final clear vote, including any re-trips.
    pub throttled: Duration,
    /// Clear vote to successful release.
    pub clearing: Duration,
}
pub(crate) fn deadline(now: Instant, delay_ns: u64) -> Result<Instant> {
    now.as_nanos()
        .checked_add(delay_ns)
        .map(Instant::from_nanos)
        .ok_or(Error::Device(Fault::Clock))
}
/// Only complete observations extend the continuous negative interval.
/// Positive edge notifications independently revoke it.
pub(crate) fn sample(
    unplug: &mut Option<Instant>,
    now: Instant,
    plugged: bool,
    required_ns: u64,
) -> bool {
    if plugged {
        *unplug = None;
        false
    } else {
        now.as_nanos()
            .saturating_sub(unplug.get_or_insert(now).as_nanos())
            > required_ns
    }
}
