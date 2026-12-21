//! Threshold arithmetic and counter snapshots.
//! linux: qcom_soc_set_wdt_bark, qcom_soc_set_wdt_bite and
//! drivers/soc/qcom/watchdog_v2.c get_wdog_sts.
use crate::{
    Invalid, Result,
    regs::{CARDRESET, COUNT_MASK, EN},
};
use core::time::Duration;
/// Round down to the same counter ticks as the millisecond interface.
/// Reject zero, oversize thresholds and an absent clock.
pub const fn threshold(d: Duration, hz: u32) -> Option<u32> {
    match watchdog::ticks(d, hz) {
        Some(t) if t != 0 && t <= COUNT_MASK => Some(t),
        _ => None,
    }
}
/// Hardware warning and reset thresholds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Warning threshold in ticks.
    pub bark: u32,
    /// Reset threshold in ticks.
    pub bite: u32,
}

impl Limits {
    /// Choose a warning deadline and grace period. A zero grace period
    /// requests a reset with no advance warning.
    pub fn new(hz: u32, warning: Duration, grace: Duration) -> Result<Self> {
        let bark = threshold(warning, hz).ok_or(Invalid::Timing)?;
        let bite = threshold(warning.saturating_add(grace), hz).ok_or(Invalid::Timing)?;
        if bite == bark && !grace.is_zero() {
            return Err(Invalid::Timing.into());
        }
        Ok(Self { bark, bite })
    }
}
/// One watchdog snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    /// Enable register including firmware flags.
    pub control: u32,
    /// Raw status word.
    pub status: u32,
    /// Programmed thresholds.
    pub limits: Limits,
}

impl Snapshot {
    /// Hardware running.
    pub const fn enabled(self) -> bool {
        self.control & EN != 0
    }
    /// Last boot followed a watchdog reset.
    pub const fn reset_cause(self) -> bool {
        self.status & CARDRESET != 0
    }
    /// Current counter, excluding the boot status bit.
    pub const fn elapsed(self) -> u32 {
        (self.status >> 1) & COUNT_MASK
    }
    /// Running past the warning threshold.
    pub const fn barking(self) -> bool {
        self.enabled() && self.limits.bark != 0 && self.elapsed() >= self.limits.bark
    }
    /// Time to reset, rounded up to nanoseconds.
    pub const fn remaining(self, hz: u32) -> Option<Duration> {
        if !self.enabled() {
            return None;
        }
        watchdog::duration(self.limits.bite.saturating_sub(self.elapsed()), hz)
    }
}
