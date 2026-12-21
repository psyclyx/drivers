//! Acquisition timing selected by pack state and power transitions.
//! linux: qg_config_s2_state, qg_update_fifo_length, qg_vbat_thresholds_config.
use crate::{Events, Invalid, Result, Sample, Sampling};

/// Effective S2 timing and the number of entries needed for S3.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cadence {
    /// Full FIFO and accumulation controls.
    pub sampling: Sampling,
    /// S3 entry qualification. One to eight readings.
    pub qualify: u8,
}
impl Cadence {
    /// S2 controls and the S3 length field. Short FIFOs force one entry.
    pub fn encode(self) -> Result<[u8; 3]> {
        if !(1..=8).contains(&self.qualify) {
            return Err(Invalid::Sampling.into());
        }
        let [mode, time] = self.sampling.encode()?;
        let entry = if self.sampling.length <= 3 {
            0
        } else {
            self.qualify - 1
        };
        Ok([mode, time, entry])
    }
    /// Observe the current cadence without applying short-FIFO policy.
    pub fn decode([mode, time, entry]: [u8; 3]) -> Result<Self> {
        Ok(Self {
            sampling: Sampling::decode([mode, time])?,
            qualify: (entry & 7) + 1,
        })
    }
    /// Drain before the next sleep qualification would overflow the FIFO.
    pub const fn drain_before_sleep(self, filled: u8) -> bool {
        filled > self.sampling.length.saturating_sub(self.qualify)
    }
}
/// Optional FIFO lengths for each acquisition mode.
#[derive(Debug, Clone, Copy)]
pub struct Rates {
    /// Ordinary cadence.
    pub normal: Cadence,
    /// Special S2 cadence in host sleep. Requires one S3 entry.
    pub sleep: Option<Sampling>,
    /// FIFO length below the low threshold.
    pub low: Option<u8>,
    /// FIFO length used while fast charging.
    pub fast: Option<u8>,
}
impl Rates {
    /// Select the highest priority request, checking the effective fields.
    pub fn select(self, fast: bool, low: bool, sleep: bool) -> Result<Cadence> {
        let mut out = self.normal;
        if self.sleep.is_some() {
            out.qualify = 1;
        }
        if let Some(entries) = self.fast.filter(|_| fast).or(self.low.filter(|_| low)) {
            out.sampling.length = entries;
        } else if let Some(deep) = self.sleep.filter(|_| sleep) {
            out.sampling = deep;
        }
        Cadence::decode(out.encode()?)
    }
}
/// Thresholds for one temperature range. Values in millivolts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Thresholds {
    /// Empty interrupt.
    pub empty_mv: u16,
    /// Low interrupt.
    pub low_mv: u16,
}
/// Normal and cold profiles for VBAT comparator programming.
#[derive(Clone, Copy, Debug)]
pub struct Bands {
    /// Strict threshold for selecting cold limits in millidegrees Celsius.
    pub cold_mc: i32,
    /// Limits at or above the threshold.
    pub normal: Thresholds,
    /// Limits below the threshold.
    pub cold: Thresholds,
}
impl Bands {
    /// Select the pack's active comparator limits.
    pub const fn select(self, temperature_mc: i32) -> Thresholds {
        if temperature_mc < self.cold_mc {
            self.cold
        } else {
            self.normal
        }
    }
}
/// Wakeup report. The owner services FIFO completion before clearing
/// interrupt latches through the parent arbiter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wake {
    /// Snapshot before clearing sticky flags.
    pub events: Events,
    /// Parent still has a latched FIFO_DONE.
    pub completed: bool,
    /// A new qualified S3 measurement for the still-present pack.
    pub relaxed: Option<Sample>,
}
