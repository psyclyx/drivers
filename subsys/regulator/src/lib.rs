//! Regulator voltage selection, ramp delay, level voting and status shared by chip
//! drivers. All voltages use µV and slew rates use µV/µs. Ranges and
//! requests include both endpoints. [sequence] orders provider calls and delays.
//!
//! Linux `drivers/regulator/helpers.c`, `regulator_map_voltage_linear`,
//! `regulator_map_voltage_linear_range` and `regulator_list_voltage_linear`.
//! A fixed output has a zero voltage step.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;

pub mod demand;
#[cfg(kani)]
mod proofs;
pub mod sequence;
pub mod shared;
pub use shared::Manager;

/// Diagnostic name.
pub const DEVICE: &str = "regulator";

/// A valid setting returned by a voltage map.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Selection {
    /// Raw selector before shifting into the hardware field.
    pub selector: u16,
    /// Voltage delivered by that selector in µV.
    pub uv: u32,
}

/// An arithmetic progression of output voltages. A nonzero first
/// selector allows for reserved encodings and OTP restrictions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinearRange {
    /// Voltage at `min_sel`.
    pub min_uv: u32,
    /// First usable selector.
    pub min_sel: u16,
    /// Last usable selector.
    pub max_sel: u16,
    /// Voltage increase per selector.
    pub step_uv: u32,
}

impl LinearRange {
    /// Linux `REGULATOR_LINEAR_RANGE` argument order. Inverted selector
    /// ranges yield no usable values.
    #[must_use]
    pub const fn new(min_uv: u32, min_sel: u16, max_sel: u16, step_uv: u32) -> Self {
        Self {
            min_uv,
            min_sel,
            max_sel,
            step_uv,
        }
    }

    /// Translate a hardware selector to µV. Reserved selectors and
    /// voltages that overflow `u32` yield `None`.
    #[inline]
    #[must_use]
    pub const fn list(self, selector: u16) -> Option<u32> {
        if selector < self.min_sel || selector > self.max_sel {
            return None;
        }
        let delta = (selector - self.min_sel) as u32;
        match delta.checked_mul(self.step_uv) {
            None => None,
            Some(rise) => self.min_uv.checked_add(rise),
        }
    }

    /// First selector that satisfies both requested limits. Round up to
    /// avoid undershooting the minimum and check the resulting voltage.
    #[inline]
    #[must_use]
    pub const fn map(self, min_uv: u32, max_uv: u32) -> Option<Selection> {
        let n = if min_uv <= self.min_uv {
            0
        } else if self.step_uv == 0 {
            return None;
        } else {
            (min_uv - self.min_uv).div_ceil(self.step_uv)
        };
        if self.min_sel > self.max_sel || n > (self.max_sel - self.min_sel) as u32 {
            return None;
        }
        let selector = self.min_sel + n as u16;
        match self.list(selector) {
            Some(uv) if uv <= max_uv => Some(Selection { selector, uv }),
            _ => None,
        }
    }

    /// Map a voltage without rounding.
    #[inline]
    #[must_use]
    pub const fn exact(self, uv: u32) -> Option<u16> {
        match self.map(uv, uv) {
            Some(v) => Some(v.selector),
            None => None,
        }
    }

    /// Keep only selectors in an inclusive subrange. Reject limits
    /// outside this range and any unrepresentable endpoint.
    #[inline]
    #[must_use]
    pub const fn restricted(self, min_sel: u16, max_sel: u16) -> Option<Self> {
        if min_sel > max_sel || self.list(max_sel).is_none() {
            return None;
        }
        match self.list(min_sel) {
            Some(min_uv) => Some(Self::new(min_uv, min_sel, max_sel, self.step_uv)),
            None => None,
        }
    }
}

/// Find the voltage at a selector in a set of disjoint selector ranges.
#[must_use]
pub fn list_ranges(ranges: &[LinearRange], selector: u16) -> Option<u32> {
    ranges.iter().find_map(|r| r.list(selector))
}

/// First usable range in descriptor order, as for Linux
/// `regulator_map_voltage_linear_range`. Supply disjoint selector ranges.
/// Order by increasing voltage to prefer the lowest matching range.
#[must_use]
pub fn map_ranges(ranges: &[LinearRange], min_uv: u32, max_uv: u32) -> Option<Selection> {
    ranges.iter().find_map(|r| r.map(min_uv, max_uv))
}

/// Select the lowest allowed nonzero table voltage. Zero entries are
/// reserved. Equal voltages prefer the lowest selector. Table indices
/// beyond a 16-bit selector are inaccessible.
#[must_use]
pub fn map_table(table: &[u32], min_uv: u32, max_uv: u32) -> Option<Selection> {
    table
        .iter()
        .copied()
        .zip(0..=u16::MAX)
        .filter(|(v, _)| *v != 0 && *v >= min_uv && *v <= max_uv)
        .min_by_key(|(v, _)| *v)
        .map(|(uv, selector)| Selection { selector, uv })
}

/// Duration to traverse an absolute voltage change at the stated slew
/// rate, rounded up to a whole µs. An unknown rate yields `None`.
#[inline]
#[must_use]
pub const fn ramp_time(from_uv: u32, to_uv: u32, uv_per_us: u32) -> Option<Duration> {
    if uv_per_us == 0 {
        return None;
    }
    Some(hw::time::us(
        from_uv.abs_diff(to_uv).div_ceil(uv_per_us) as u64
    ))
}

/// Settling time for a regulator write that can lose its reply.
///
/// [Arm](Self::arm) before submitting a write. Call [finish](Self::finish)
/// on acknowledgement and before any recovery write, including rollback.
/// After a lost reply, quiesce the transport first. The first finish then
/// waits a full interval from the latest possible completion. A cancelled
/// wait keeps its deadline, even if the voltage selector already reads
/// back the requested value.
#[derive(Debug, Default)]
pub struct Settle {
    unconfirmed: Duration,
    wait: hw::wait::Delay,
}

impl Settle {
    /// No outstanding transition.
    pub const fn new() -> Self {
        Self {
            unconfirmed: Duration::ZERO,
            wait: hw::wait::Delay::new(),
        }
    }

    /// Retain the longest unconfirmed interval. Finish before starting a
    /// dependent operation. Independent writes can share one wait.
    pub fn arm(&mut self, duration: Duration) {
        self.unconfirmed = self.unconfirmed.max(duration);
    }

    /// A write or wait has yet to be reconciled with the clock.
    pub const fn pending(&self) -> bool {
        !self.unconfirmed.is_zero() || self.wait.pending()
    }

    /// Drain any outstanding interval using the original monotonic clock.
    pub async fn finish<H: hw::Sleep + ?Sized>(&mut self, h: &H) {
        if !self.unconfirmed.is_zero() {
            self.wait
                .arm(h.now(), core::mem::take(&mut self.unconfirmed));
        }
        self.wait.finish(h).await;
    }
}

/// Output condition, independent of the requested operating mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// Disabled.
    Off,
    /// Enabled and regulating.
    On,
    /// Enabled with the pass element in bypass.
    Bypass,
    /// Enabled but faulted or outside regulation.
    Error,
}

hw::flags! {
    /// Linux `REGULATOR_ERROR_*` from `include/linux/regulator/consumer.h`.
    pub struct Faults(u16){
        /// Output below threshold.
        UNDER_VOLTAGE = 1, "REGULATOR_ERROR_UNDER_VOLTAGE";
        /// Current limit exceeded.
        OVER_CURRENT = 2, "REGULATOR_ERROR_OVER_CURRENT";
        /// Output outside regulation.
        REGULATION_OUT = 3, "REGULATOR_ERROR_REGULATION_OUT";
        /// Regulator failure.
        FAIL = 4, "REGULATOR_ERROR_FAIL";
        /// Thermal limit exceeded.
        OVER_TEMP = 5, "REGULATOR_ERROR_OVER_TEMP";
        /// Low voltage warning.
        UNDER_VOLTAGE_WARN = 6, "REGULATOR_ERROR_UNDER_VOLTAGE_WARN";
        /// High current warning.
        OVER_CURRENT_WARN = 7, "REGULATOR_ERROR_OVER_CURRENT_WARN";
        /// High voltage warning.
        OVER_VOLTAGE_WARN = 8, "REGULATOR_ERROR_OVER_VOLTAGE_WARN";
        /// Thermal warning.
        OVER_TEMP_WARN = 9, "REGULATOR_ERROR_OVER_TEMP_WARN";
    }
}

/// One consumer's minimum performance level on a shared regulator.
///
/// The numeric levels come from the supply provider. Zero withdraws
/// this consumer. Pass the transport separately so a clock controller
/// can change multiple rails serviced by a single firmware endpoint.
pub trait Level<B: ?Sized = ()> {
    /// Provider-specific failure.
    type Error: hw::error::BusError;
    /// Submit and settle a new minimum before returning success.
    fn level<H: hw::Diag + hw::Sleep + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>>;
}

/// A provider that can retain a performance floor independently of
/// this client's enable signal. Use a separate [Level::level] call
/// with zero to withdraw both contributions.
pub trait Standby<B: ?Sized = ()>: Level<B> {
    /// Keep this minimum level if any other client enables the rail.
    /// This client no longer requests that the rail remain powered.
    fn standby<H: hw::Diag + hw::Sleep + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>>;
}

/// Supply maintained at a fixed, externally guaranteed performance level.
/// Rejects requests that require a higher level.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct FixedLevel(pub u16);
impl<B: ?Sized> Level<B> for FixedLevel {
    type Error = hw::Kind;
    fn level<H: hw::Diag + hw::Sleep + ?Sized>(
        &mut self,
        _: &mut B,
        _: &H,
        level: u16,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>> {
        core::future::ready(if level <= self.0 {
            Ok(())
        } else {
            Err(hw::Kind::Unsupported)
        })
    }
}
