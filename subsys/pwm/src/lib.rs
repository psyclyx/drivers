//! Shared pulse-width modulation requests. A provider owns the hardware
//! and accepts a borrowed bus when sharing it with a consumer.
//! linux: include/linux/pwm.h, pwm_state and pwm_apply_state.
#![no_std]
#![forbid(unsafe_code)]
use hw::{Diag, Sleep};
#[cfg(kani)]
mod proofs;
/// Diagnostic name.
pub const DEVICE: &str = "pwm";
/// One recurring positive pulse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pulse {
    /// Period in ns.
    pub period_ns: u64,
    /// Active portion in ns.
    pub duty_ns: u64,
}

impl Pulse {
    /// Set a duty ratio, rounding down to nanoseconds. A zero duty cycle
    /// can still represent a configured, enabled channel.
    pub const fn ratio(period_ns: u64, part: u32, total: u32) -> Option<Self> {
        if period_ns == 0 || total == 0 || part > total {
            return None;
        }
        Some(Self {
            period_ns,
            duty_ns: ((period_ns as u128 * part as u128) / total as u128) as u64,
        })
    }
    /// Valid nonzero period and duty within the period.
    pub const fn valid(self) -> bool {
        self.period_ns != 0 && self.duty_ns <= self.period_ns
    }
    /// Translate duty to a count, rounding down. Full-scale returns
    /// `ticks`. The provider handles saturation or a force-high bit.
    pub const fn active(self, ticks: u16) -> Option<u16> {
        if !self.valid() || ticks == 0 {
            return None;
        }
        Some((self.duty_ns as u128 * ticks as u128 / self.period_ns as u128) as u16)
    }
}
/// Borrowed pattern of PWM duty percentages.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pattern<'a> {
    /// Entries in table order, each from zero through 100.
    pub percent: &'a [u8],
    /// Duration of one step in milliseconds.
    pub step_ms: u16,
    /// Additional steps held at the first entry.
    pub pause_low: u8,
    /// Additional steps held at the last entry.
    pub pause_high: u8,
    /// Start at the last entry.
    pub descending: bool,
    /// Start again after reaching the end.
    pub repeat: bool,
    /// Alternate ramp direction.
    pub alternate: bool,
}

impl Pattern<'_> {
    /// Check consumer values independently of provider RAM capacity.
    pub fn valid(self) -> bool {
        self.step_ms != 0 && !self.percent.is_empty() && self.percent.iter().all(|&p| p <= 100)
    }
}
/// Complete output request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signal<'a> {
    /// Disable the output.
    Off,
    /// Repeating pulse.
    Fixed(Pulse),
    /// Hardware pattern.
    Modulated {
        /// Carrier period in ns.
        period_ns: u64,
        /// Duty cycle over time.
        pattern: Pattern<'a>,
    },
}

impl Signal<'_> {
    /// Check the complete request before a consumer changes its wiring.
    pub fn valid(self) -> bool {
        match self {
            Self::Off => true,
            Self::Fixed(p) => p.valid(),
            Self::Modulated { period_ns, pattern } => period_ns > 0 && pattern.valid(),
        }
    }
}
/// Bank of PWM channels sharing a bus or resource domain. Implementors
/// consume borrowed pattern data before the future completes. Serialize
/// all changes to the bank and recover both ends after cancellation.
pub trait Pwm<B: ?Sized = ()> {
    /// Provider failure.
    type Error: hw::error::BusError;
    /// Set one output. Other live channels keep their settings. Some
    /// hardware can also synchronize pattern phases within a group.
    fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        channel: u8,
        signal: Signal<'_>,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>>;
}
