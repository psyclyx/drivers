//! Pinned measurement fields and counter arithmetic.
use hw::Instant;
use perf::{Activity, Event};
/// Treatment of a counter that reads lower than its baseline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decrease {
    /// Extend modulo 2^64 as for Linux perf totals.
    Wrap,
    /// Count only the new value as in gs_perf_mon.
    Restart,
}

impl Decrease {
    /// Difference between successive reads.
    #[must_use]
    #[inline]
    pub const fn delta(self, new: u64, old: u64) -> u64 {
        if matches!(self, Self::Restart) && new < old {
            new
        } else {
            new.wrapping_sub(old)
        }
    }
}
/// Common CPU counters shared by memory, cache and compute monitors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fields<T> {
    /// Core cycles.
    pub cycles: T,
    /// Retired instructions.
    pub instructions: Option<T>,
    /// Backend stalls.
    pub stall: Option<T>,
    /// Memory backend stalls.
    pub memory_stall: Option<T>,
    /// L2 refills.
    pub l2: Option<T>,
    /// Last-level misses.
    pub l3: Option<T>,
    /// L2 writebacks.
    pub writeback: Option<T>,
    /// Last-level accesses.
    pub access: Option<T>,
}

/// Per-CPU PMU and AMU selections.
pub type Events = Fields<Event>;
/// Delta for each measurement in one interval.
pub type Counts = Fields<u64>;
pub(crate) const N: usize = 8;
impl Events {
    /// Default common events for the Qualcomm monitor.
    /// linux: arm-memlat-mon.c memlat_cpu_grp_probe.
    pub const PMU: Self = Self {
        cycles: Event::Raw(0x11),
        instructions: Some(Event::Raw(8)),
        stall: None,
        memory_stall: None,
        l2: None,
        l3: None,
        writeback: None,
        access: None,
    };
    /// Architectural activity counters. Cache selectors are CPU specific.
    pub const AMU: Self = Self {
        cycles: Event::Activity(Activity::Cycles),
        instructions: Some(Event::Activity(Activity::Instructions)),
        memory_stall: Some(Event::Activity(Activity::MemoryStall)),
        ..Self::PMU
    };
    /// Field order used in a group. Duplicate events use one hardware slot.
    #[must_use]
    pub const fn group(self) -> [Option<Event>; N] {
        [
            Some(self.cycles),
            self.instructions,
            self.stall,
            self.memory_stall,
            self.l2,
            self.l3,
            self.writeback,
            self.access,
        ]
    }
    /// Assemble counts from ordered measurements. Missing fields stay absent.
    #[inline]
    #[must_use]
    pub fn decode(self, raw: [u64; N]) -> Counts {
        Counts {
            cycles: raw[0],
            instructions: self.instructions.map(|_| raw[1]),
            stall: self.stall.map(|_| raw[2]),
            memory_stall: self.memory_stall.map(|_| raw[3]),
            l2: self.l2.map(|_| raw[4]),
            l3: self.l3.map(|_| raw[5]),
            writeback: self.writeback.map(|_| raw[6]),
            access: self.access.map(|_| raw[7]),
        }
    }
}
/// An interval measured in whole microseconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Last sample timestamp.
    pub end: Instant,
    /// Elapsed microseconds.
    pub elapsed_us: u64,
    /// Events measured since the last read.
    pub delta: Counts,
    /// Zero while active, one in C1, two in C2 and so on.
    pub idle: u8,
}

impl Sample {
    /// Exclude an old measurement after a stopped tick or CPU hotplug.
    #[must_use]
    #[inline]
    pub const fn fresh(self, now: Instant, max_age_us: u64) -> bool {
        let n = now.as_nanos();
        let end = self.end.as_nanos();
        n >= end && n - end <= max_age_us.saturating_mul(1000)
    }
}
