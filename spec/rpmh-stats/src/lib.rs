//! Qualcomm RPMh master sleep statistics shared through SMEM.
//!
//! linux: drivers/soc/qcom/rpmh_master_stat.h and
//! subsystem_sleep_stats.c, and the same records in qcom_stats.c of the
//! SM8850 kernel. [`Record`] contains firmware timer ticks.
//! Read the counter in the same domain and include residency still in
//! progress with [`Record::observe`]. Discard the baseline after reset.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#[cfg(kani)]
mod proofs;
use core::time::Duration;
use hw::ByteSource;

/// One msm_rpmh_master_stats record.
pub const BYTES: usize = 32;
/// SMEM item numbers. Select the partition separately. Different
/// subsystem hosts can publish records at the same item number.
pub mod item {
    /// Modem.
    pub const MODEM: u16 = 605;
    /// Wireless subsystem.
    pub const WIRELESS: u16 = 605;
    /// Audio DSP.
    pub const AUDIO: u16 = 606;
    /// Compute DSP.
    pub const COMPUTE: u16 = 607;
    /// Sensor low-power island.
    pub const SENSOR: u16 = 608;
    /// Display.
    pub const DISPLAY: u16 = 610;
    /// SoC control processor. SMEM host 19 on SM8850.
    pub const SOCCP: u16 = 607;
    /// Display control processor. SMEM host 22 on SM8850.
    pub const DCP: u16 = 607;
    /// Audio or sensor island.
    pub const ISLAND: u16 = 613;
    /// Application processors.
    pub const APPS: u16 = 631;
}
/// Firmware counters for one subsystem.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    /// Format revision.
    pub version: u32,
    /// Completed or reported sleep entries.
    pub count: u32,
    /// Most recent sleep entry tick.
    pub last_entered: u64,
    /// Most recent wake tick.
    pub last_exited: u64,
    /// Sleep duration accumulated in completed intervals.
    pub accumulated: u64,
}

impl Record {
    /// Decode the first record from a byte slice or synchronized DMA view.
    #[inline]
    pub fn parse<B: ByteSource + ?Sized>(src: &B) -> Option<Self> {
        Self::parse_at(src, 0)
    }
    /// Read a record at a byte offset with no alignment requirement.
    #[inline]
    pub fn parse_at<B: ByteSource + ?Sized>(src: &B, offset: usize) -> Option<Self> {
        if src.len().checked_sub(offset)? < BYTES {
            return None;
        }
        Some(Self {
            version: src.u32_at(offset),
            count: src.u32_at(offset + 4),
            last_entered: src.u64_at(offset + 8),
            last_exited: src.u64_at(offset + 16),
            accumulated: src.u64_at(offset + 24),
        })
    }
    /// Firmware has reported a sleep entry more recent than the last exit.
    pub const fn asleep(self) -> bool {
        self.last_entered > self.last_exited
    }
    /// Snapshot cumulative residency at the supplied counter value.
    /// Reject future timestamps, wraparound and overflowing accumulators.
    /// linux: msm_rpmh_master_stats_print_data.
    pub fn observe(self, now: u64) -> Option<Observation> {
        if self.last_exited > now || self.last_entered > now {
            return None;
        }
        let open = if self.asleep() {
            now - self.last_entered
        } else {
            0
        };
        Some(Observation {
            version: self.version,
            count: self.count,
            now,
            asleep: self.accumulated.checked_add(open)?,
        })
    }
    /// Include a fully observed profile interval in a host-maintained record.
    /// linux: msm_rpmh_apss_master_stats_update. Invalid order, overlap and
    /// overflow leave the original value unchanged.
    pub fn completed(self, entry: u64, exit: u64) -> Option<Self> {
        if self.asleep() || entry < self.last_exited {
            return None;
        }
        let duration = exit.checked_sub(entry)?;
        Some(Self {
            version: self.version,
            count: self.count.checked_add(1)?,
            last_entered: entry,
            last_exited: exit,
            accumulated: self.accumulated.checked_add(duration)?,
        })
    }
}
/// Sleep accounting including an open interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Observation {
    /// Firmware revision.
    pub version: u32,
    /// Entry count as reported.
    pub count: u32,
    /// Observation counter.
    pub now: u64,
    /// Total sleep ticks including current sleep.
    pub asleep: u64,
}

impl Observation {
    /// Compare snapshots of the same master in a single boot epoch.
    /// Return None if the clock, counters or revision disagree.
    pub fn since(self, earlier: Self) -> Option<Interval> {
        if self.version != earlier.version {
            return None;
        }
        let elapsed = self.now.checked_sub(earlier.now)?;
        let asleep = self.asleep.checked_sub(earlier.asleep)?;
        if elapsed == 0 || asleep > elapsed {
            return None;
        }
        Some(Interval {
            elapsed,
            asleep,
            entries: self.count.checked_sub(earlier.count)?,
        })
    }
}
/// Validated difference of two observations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interval {
    elapsed: u64,
    asleep: u64,
    entries: u32,
}
impl Interval {
    /// Total observation window in ticks.
    pub const fn elapsed(self) -> u64 {
        self.elapsed
    }
    /// Sleep residency in ticks.
    pub const fn asleep(self) -> u64 {
        self.asleep
    }
    /// Number of sleep entries counted during the interval.
    pub const fn entries(self) -> u32 {
        self.entries
    }
    /// Floor of sleep residency as an integer percentage.
    pub fn percent(self) -> u8 {
        ((u128::from(self.asleep) * 100) / u128::from(self.elapsed)) as u8
    }
}
/// Convert uniform ticks to time, rounding down to whole nanoseconds.
pub fn duration(ticks: u64, hz: u64) -> Option<Duration> {
    let seconds = ticks.checked_div(hz)?;
    let nanos = (u128::from(ticks % hz) * 1_000_000_000 / u128::from(hz)) as u32;
    Some(Duration::new(seconds, nanos))
}
