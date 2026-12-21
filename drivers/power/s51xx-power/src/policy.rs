//! PCIe dynamic speed. linux: cpif_tp_monitor.c tpmon_calc_rx_speed,
//! modem_ctrl_s5100.c DEFAULT_TP_THRESHOLD and DEFAULT_TP_HYSTERESIS.
use crate::{Invalid, Result};
use hw::Instant;

/// linux: tpmon_calc_rx_speed_internal. The validated interval is at
/// least one millisecond, so the converted rate always fits in u64.
pub(crate) fn mbps(total: u64, elapsed: u128) -> u64 {
    (u128::from(total) * 8 / elapsed / 1000) as u64
}

/// Requested generation relative to the trained link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Speed {
    /// PCIe Gen1.
    Minimum,
    /// Highest generation validated for this link.
    Maximum,
}

/// Receive rate hysteresis in decimal megabits per second.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Policy {
    /// At or below this value, request Gen1.
    pub threshold: u32,
    /// Hold speed up to threshold plus this amount.
    pub hysteresis: u32,
}
impl Policy {
    /// Linux fallback if the host supplied no thresholds.
    pub const LINUX: Self = Self {
        threshold: 500,
        hysteresis: 100,
    };
    /// Desired speed, or `None` inside the hysteresis band.
    pub const fn target(self, mbps: u64) -> Option<Speed> {
        if mbps <= self.threshold as u64 {
            Some(Speed::Minimum)
        } else if mbps > self.threshold as u64 + self.hysteresis as u64 {
            Some(Speed::Maximum)
        } else {
            None
        }
    }
}
/// One complete throughput sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sample {
    /// Integer decimal megabits per second.
    pub mbps: u64,
    /// Suggested speed before applying current link and system policy.
    pub target: Option<Speed>,
}
/// Aggregate bytes over an integration-specific sampling interval.
pub struct Monitor {
    min: u32,
    max: u32,
    start: Instant,
    bytes: u64,
}
impl Monitor {
    /// Time bounds in milliseconds. An overly late sample is discarded.
    pub fn new(start: Instant, min: u32, max: u32) -> Result<Self> {
        if min == 0 || max < min {
            return Err(Invalid::Policy.into());
        }
        Ok(Self {
            min,
            max,
            start,
            bytes: 0,
        })
    }
    /// Add received bytes from each data queue.
    pub fn add(&mut self, bytes: u64) {
        self.bytes = self.bytes.saturating_add(bytes);
    }
    /// Take a new measurement if due. Early reads retain all bytes.
    pub fn sample(&mut self, now: Instant, policy: Policy) -> Option<Sample> {
        let elapsed = now.since(self.start).as_millis();
        if elapsed < u128::from(self.min) {
            return None;
        }
        self.start = now;
        let total = core::mem::take(&mut self.bytes);
        if elapsed > u128::from(self.max) {
            return None;
        }
        let mbps = mbps(total, elapsed);
        Some(Sample {
            mbps,
            target: policy.target(mbps),
        })
    }
}
