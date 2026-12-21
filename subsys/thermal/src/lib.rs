//! Calibrated sensors, cached thermal zones and negative temperature coefficient thermistor
//! calibration for ADC drivers.
//! Supply calibration in the same units as the measurement. Conversion
//! to and from millidegrees Celsius uses integer interpolation.
#![no_std]
#![forbid(unsafe_code)]
/// Bind a hardware provider to the caller's transport for a cooling vote.
/// The borrow can be short lived so devices on one bus can share a worker.
pub struct Connection<'a, P: ?Sized, B: ?Sized> {
    /// Clock, voltage or firmware service.
    pub provider: &'a mut P,
    /// External bus.
    pub bus: &'a mut B,
}

/// One calibrated temperature input. Use a short-lived adapter to
/// lend an acquisition engine to a client sharing its peripheral bus.
/// Recovery from interrupted conversions belongs to that engine.
pub trait Sensor<B: ?Sized = ()> {
    /// Provider failure with a common bus classification.
    type Error: hw::error::BusError;
    /// Start a fresh conversion and return millidegrees Celsius.
    fn temperature<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> impl core::future::Future<Output = core::result::Result<i32, Self::Error>>;
}

/// A cooling device. The policy owner chooses a device-specific state
/// from zero through [Cooling::maximum]. State zero removes the thermal
/// request. Consult the driver for the ordering of nonzero states.
pub trait Cooling<B: ?Sized = ()> {
    /// Driver error with common bus classification.
    type Error: hw::error::BusError;
    /// Highest supported state.
    fn maximum(&self) -> u32;
    /// Last acknowledged state.
    fn current(&self) -> u32;
    /// Apply a state and await the provider's acknowledgement. Recover
    /// failed transactions before issuing unrelated changes.
    fn cool<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        state: u32,
    ) -> impl core::future::Future<Output = core::result::Result<(), Self::Error>>;
}
/// Diagnostic name.
pub const DEVICE: &str = "thermal";
/// Nonblocking view of a provider's last valid readings. The owner
/// updates and invalidates the cache, including after power loss.
/// Reading it must never initiate a transfer or wait for a conversion.
///
/// ```
/// use thermal::Zones;
/// struct Sensors([Option<i32>; 2]);
/// impl Zones for Sensors {
///     type Id = usize;
///     fn cached_temperature(&self, id: usize) -> Option<i32> {
///         self.0.get(id).copied().flatten()
///     }
/// }
/// let sensors = Sensors([Some(-1_250), None]);
/// assert_eq!(sensors.cached_temperature(0), Some(-1_250));
/// assert_eq!(sensors.cached_temperature(1), None);
/// assert_eq!(sensors.cached_temperature(2), None);
/// ```
pub trait Zones {
    /// Provider-local zone or sensor identifier.
    type Id: Copy + Eq;
    /// Millidegrees Celsius, or `None` for an unknown, stale or
    /// unavailable reading.
    fn cached_temperature(&self, id: Self::Id) -> Option<i32>;
}
/// A rising trip and its hysteresis width, in millidegrees Celsius.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Trip {
    /// Temperature of the rising edge.
    pub temperature: i32,
    /// Distance from the rising edge to the falling edge.
    pub hysteresis: u32,
}

/// Nearest thermal boundaries in millidegrees Celsius. A missing bound
/// means there is no edge in that direction. Sensor drivers decide how
/// to mask or saturate the corresponding comparator.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Window {
    /// Falling edge below the observation.
    pub low: Option<i32>,
    /// Rising edge above the observation.
    pub high: Option<i32>,
}

impl Window {
    /// Select the next pair of edges from enabled trips in any order.
    /// Skip equality to avoid immediately retriggering the interrupt.
    /// A falling edge below the signed measurement range is unreachable.
    /// linux: thermal_helpers.c thermal_zone_set_trips.
    pub fn around(value: i32, trips: &[Trip]) -> Self {
        let mut result = Self::default();
        for trip in trips {
            if let Some(low) = trip.temperature.checked_sub_unsigned(trip.hysteresis)
                && low < value
                && result.low.is_none_or(|old| low > old)
            {
                result.low = Some(low);
            }
            let high = trip.temperature;
            if high > value && result.high.is_none_or(|old| high < old) {
                result.high = Some(high);
            }
        }
        result
    }
}

/// Thermistor calibration errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Need at least two points in strictly increasing temperature and decreasing sensor value.
    Order,
    /// Trip point outside the calibrated interval.
    Range,
}

/// Which end of an NTC segment gets the fractional part.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rounding {
    /// Lower temperature or higher ADC code.
    Colder,
    /// Higher temperature or lower ADC code.
    Hotter,
}

/// Monotonic, caller-supplied NTC curve. Each point is a raw code, voltage or
/// resistance and its temperature in millidegrees Celsius. The input
/// decreases as temperature increases.
#[derive(Clone, Copy, Debug)]
pub struct Curve<'a>(&'a [(u32, i32)]);
fn interpolate(distance: u32, span: u32, change: u32) -> u32 {
    (u64::from(distance) * u64::from(change) / u64::from(span)) as u32
}
impl<'a> Curve<'a> {
    /// Check ordering once so forward and inverse lookups are unambiguous.
    pub const fn new(points: &'a [(u32, i32)]) -> Result<Self, Error> {
        if points.len() < 2 {
            return Err(Error::Order);
        }
        let mut i = 1;
        while i < points.len() {
            let (x, y) = points[i - 1];
            if x <= points[i].0 || y >= points[i].1 {
                return Err(Error::Order);
            }
            i += 1;
        }
        Ok(Self(points))
    }
    /// Interpolate toward the colder point, saturating at the endpoints.
    pub fn temperature(self, value: u32) -> i32 {
        self.temperature_rounded(value, Rounding::Colder)
    }
    /// Interpolate a measurement with the device's rounding convention.
    /// The direction applies even below zero.
    pub fn temperature_rounded(self, value: u32, rounding: Rounding) -> i32 {
        let index = self.0.partition_point(|p| p.0 > value);
        if index == 0 {
            return self.0[0].1;
        }
        let (x, y) = self.0[index - 1];
        if index == self.0.len() {
            return y;
        }
        let (u, v) = self.0[index];
        let change = v.abs_diff(y);
        match rounding {
            Rounding::Colder => y.saturating_add_unsigned(interpolate(x - value, x - u, change)),
            Rounding::Hotter => v.saturating_sub_unsigned(interpolate(value - u, x - u, change)),
        }
    }
    /// Invert a temperature for a trip, rounding toward the colder point.
    pub fn threshold(self, temp: i32) -> Result<u32, Error> {
        self.threshold_rounded(temp, Rounding::Colder)
    }
    /// Invert with a specific rounding direction. Out-of-range trips
    /// return an error under either convention.
    pub fn threshold_rounded(self, temp: i32, rounding: Rounding) -> Result<u32, Error> {
        let index = self.0.partition_point(|p| p.1 < temp);
        if index == self.0.len() || temp < self.0[0].1 {
            return Err(Error::Range);
        }
        if index == 0 {
            return Ok(self.0[0].0);
        }
        let (x, y) = self.0[index - 1];
        let (u, v) = self.0[index];
        let span = v.abs_diff(y);
        Ok(match rounding {
            Rounding::Colder => x - interpolate(temp.abs_diff(y), span, x - u),
            Rounding::Hotter => u + interpolate(v.abs_diff(temp), span, x - u),
        })
    }
}

#[cfg(kani)]
mod proofs {
    use super::{Trip, Window, interpolate};

    #[kani::proof]
    #[kani::unwind(3)]
    fn strict_trip_edges() {
        let x: i32 = kani::any();
        let trips: [Trip; 2] = core::array::from_fn(|_| Trip {
            temperature: kani::any(),
            hysteresis: kani::any(),
        });
        let w = Window::around(x, &trips);
        assert!(w.low.is_none_or(|t| t < x));
        assert!(w.high.is_none_or(|t| t > x));
        for t in trips {
            let low = i64::from(t.temperature) - i64::from(t.hysteresis);
            if low >= i64::from(i32::MIN) && low < i64::from(x) {
                assert!(w.low.is_some_and(|v| i64::from(v) >= low));
            }
            if t.temperature > x {
                assert!(w.high.is_some_and(|v| v <= t.temperature));
            }
        }
    }
    #[kani::proof]
    fn byte_interpolation_stays_in_span() {
        let d = u32::from(kani::any::<u8>());
        let change = u32::from(kani::any::<u8>());
        let span = u32::from(kani::any::<u8>());
        kani::assume(span > 0 && d <= span);
        assert!(interpolate(d, span, change) <= change);
    }
}
