//! Unipolar voltage samples from a host-selected ADC channel.
//!
//! The provider owns calibration and prescaling. A single reading
//! initiates a fresh conversion under the provider's hardware deadline.
//! Callers provide analog settling, physical topology and sensor curves.
//! Serialize channel users with the rest of the peripheral bus. Recover
//! interrupted requests through the provider before reusing the ADC.
#![no_std]
#![forbid(unsafe_code)]
use core::num::NonZeroU8;
use hw::{Diag, Sleep, error::BusError};

/// Diagnostic label.
pub const DEVICE: &str = "adc";
/// A calibrated single-ended input. A channel includes any settings
/// required to recover the voltage before the analog prescaler.
pub trait Voltage<B: ?Sized = ()> {
    /// Physical input and conversion settings.
    type Channel: Copy;
    /// Provider error with shared classification.
    type Error: BusError;
    /// Trigger a new conversion. Return microvolts referred to ground.
    fn microvolts<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        channel: Self::Channel,
    ) -> impl Future<Output = Result<u32, Self::Error>>;
}
impl<B: ?Sized, A: Voltage<B> + ?Sized> Voltage<B> for &mut A {
    type Channel = A::Channel;
    type Error = A::Error;
    fn microvolts<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        channel: Self::Channel,
    ) -> impl Future<Output = Result<u32, Self::Error>> {
        (**self).microvolts(b, h, channel)
    }
}
/// Observed limits and integer mean of consecutive conversions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Samples {
    /// Minimum in microvolts.
    pub min: u32,
    /// Maximum in microvolts.
    pub max: u32,
    /// Mean in microvolts rounded down.
    pub mean: u32,
}
/// Collect a bounded number of samples. Stop at the first failed
/// conversion. No partial average is returned.
pub async fn measure<B: ?Sized, A: Voltage<B> + ?Sized, H: Sleep + Diag + ?Sized>(
    adc: &mut A,
    b: &mut B,
    h: &H,
    channel: A::Channel,
    count: NonZeroU8,
) -> Result<Samples, A::Error> {
    let first = adc.microvolts(b, h, channel).await?;
    let mut min = first;
    let mut max = first;
    let mut total = u64::from(first);
    for _ in 1..count.get() {
        let uv = adc.microvolts(b, h, channel).await?;
        min = min.min(uv);
        max = max.max(uv);
        total += u64::from(uv);
    }
    Ok(Samples {
        min,
        max,
        mean: (total / u64::from(count.get())) as u32,
    })
}
/// Inclusive voltage limits in microvolts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Window {
    low: u32,
    high: u32,
}
impl Window {
    /// Reject inverted limits.
    pub const fn new(low: u32, high: u32) -> Option<Self> {
        if low > high {
            None
        } else {
            Some(Self { low, high })
        }
    }
    /// Absolute tolerance around a nominal level. Intersect with the
    /// representable voltage range near zero and the upper limit.
    pub const fn around(uv: u32, tolerance: u32) -> Self {
        Self {
            low: uv.saturating_sub(tolerance),
            high: uv.saturating_add(tolerance),
        }
    }
    /// Both inclusive endpoints.
    pub const fn limits(self) -> (u32, u32) {
        (self.low, self.high)
    }
    /// Single reading within limits.
    pub const fn contains(self, uv: u32) -> bool {
        uv >= self.low && uv <= self.high
    }
    /// All readings within limits.
    pub const fn accepts(self, samples: Samples) -> bool {
        self.contains(samples.min) && self.contains(samples.max)
    }
}
/// Resistive divider with a known upper resistor and a grounded sensor.
/// The ADC input must have negligible loading or an equivalent effective
/// upper resistance supplied by the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PullUp {
    rail_uv: u32,
    ohms: u32,
}
impl PullUp {
    /// Nonzero bias voltage and resistance.
    pub const fn new(rail_uv: u32, ohms: u32) -> Option<Self> {
        if rail_uv == 0 || ohms == 0 {
            None
        } else {
            Some(Self { rail_uv, ohms })
        }
    }
    /// Infer whole ohms, rounding down. An open circuit, a voltage at or
    /// above the rail, or a value wider than 32 bits returns `None`.
    pub const fn resistance(self, uv: u32) -> Option<u32> {
        if uv >= self.rail_uv {
            return None;
        }
        let value = (uv as u64) * (self.ohms as u64) / ((self.rail_uv - uv) as u64);
        if value > u32::MAX as u64 {
            None
        } else {
            Some(value as u32)
        }
    }
    /// Ideal voltage in microvolts for a finite resistance, rounded down.
    pub const fn voltage(self, sensor_ohms: u32) -> u32 {
        ((sensor_ohms as u64) * (self.rail_uv as u64) / ((self.ohms as u64) + (sensor_ohms as u64)))
            as u32
    }
}
#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn window() {
        let uv: u32 = kani::any();
        let center: u32 = kani::any();
        let width: u32 = kani::any();
        let w = Window::around(center, width);
        assert_eq!(w.contains(uv), uv.abs_diff(center) <= width);
        assert!(w.contains(center));
        let (lo, hi) = w.limits();
        assert_eq!(Window::new(lo, hi), Some(w));
    }
    #[kani::proof]
    fn divider_endpoints() {
        let rail: u32 = kani::any();
        let resistance: u32 = kani::any();
        if let Some(pull) = PullUp::new(rail, resistance) {
            assert_eq!(pull.resistance(0), Some(0));
            assert_eq!(pull.resistance(rail), None);
            assert_eq!(pull.voltage(0), 0);
        } else {
            assert!(rail == 0 || resistance == 0);
        }
    }
}
