//! Shared CPU idle state tracking.
//!
//! ## Layers
//!
//! [Limits] carries an absolute wake time and exit latency limit.
//! [Timing] tests a supplied low-power state against those limits.
//! [Tracker] records each CPU's vote and aggregates any subset of the
//! online CPUs. Inspired by Linux cluster_prepare, cpus_busy and
//! get_cluster_sleep_time in the Qualcomm and Exynos cpuidle drivers.
//!
//! ## Who owns what
//!
//! The platform driver owns topology, idle-state tables, power modes
//! and firmware calls. The host owns CPU scheduling and estimates. The
//! tracker uses logical CPU numbers. Serialize access under the host's
//! domain lock. Drop the lock before executing a blocking idle instruction.
//!
//! ## Lifecycle
//!
//! Set the initial online mask. Enter once before each idle transition,
//! including idle states that keep the CPU powered. The last online
//! member to vote may prepare the shared domain. On first wake or a
//! failed entry, unwind shared resources and withdraw the CPU vote.
//! Update online membership only after unwinding affected domains.
#![no_std]
#![forbid(unsafe_code)]
pub mod exynos;
use hw::Instant;
#[cfg(kani)]
mod proofs;
/// Diagnostic name.
pub const DEVICE: &str = "cpuidle";
/// Logical CPU bit, absent for an unrepresentable index.
#[inline]
#[must_use]
pub const fn bit(cpu: usize) -> Option<u64> {
    if cpu < 64 { Some(1 << cpu) } else { None }
}
/// Mask of the first `count` logical CPUs.
#[inline]
#[must_use]
pub const fn mask(count: usize) -> Option<u64> {
    match count {
        0 => Some(0),
        1..=64 => Some(u64::MAX >> (64 - count)),
        _ => None,
    }
}
/// Constraints on one idle interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Earliest required wake event, absent for indefinite sleep.
    pub wake: Option<Instant>,
    /// Longest acceptable exit latency, in microseconds.
    pub latency_us: u32,
}

impl Limits {
    /// No deadline or exit latency constraint.
    pub const ANY: Self = Self {
        wake: None,
        latency_us: u32::MAX,
    };
    /// Time left in nanoseconds. An elapsed deadline returns zero.
    #[inline]
    #[must_use]
    pub const fn remaining_ns(self, now: Instant) -> u64 {
        match self.wake {
            Some(t) => t.as_nanos().saturating_sub(now.as_nanos()),
            None => u64::MAX,
        }
    }
    /// Retain the tighter limit on each axis.
    #[inline]
    #[must_use]
    pub fn combine(self, rhs: Self) -> Self {
        Self {
            wake: match (self.wake, rhs.wake) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, b) => a.or(b),
            },
            latency_us: self.latency_us.min(rhs.latency_us),
        }
    }
}
/// One state from the supplied idle table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Entry latency in microseconds.
    pub entry_us: u32,
    /// Exit latency in microseconds.
    pub exit_us: u32,
    /// Minimum useful interval in microseconds.
    pub minimum_us: u32,
}

impl Timing {
    /// Check both the transition budget and minimum residency. The
    /// latter can already include the transition cost.
    #[inline]
    #[must_use]
    pub const fn fits(self, now: Instant, limits: Limits) -> bool {
        let span = limits.remaining_ns(now);
        self.exit_us <= limits.latency_us
            && span >= (self.entry_us as u64 + self.exit_us as u64) * 1000
            && span >= self.minimum_us as u64 * 1000
    }
}
/// One CPU request or the common limits of a group.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vote {
    /// Ordered idle level, zero is the shallowest.
    pub level: u8,
    /// Wake and latency requirements.
    pub limits: Limits,
}

impl Vote {
    /// Minimum depth and most restrictive wake requirements.
    #[inline]
    #[must_use]
    pub fn combine(self, other: Self) -> Self {
        Self {
            level: self.level.min(other.level),
            limits: self.limits.combine(other.limits),
        }
    }
}
/// Votes for at most 64 logical CPU slots. No hidden locks or atomics.
pub struct Tracker<const N: usize> {
    online: u64,
    idle: u64,
    votes: [Option<Vote>; N],
}
impl<const N: usize> Tracker<N> {
    /// Attach a nonempty topology. All CPUs may initially be offline.
    #[must_use]
    pub const fn new(online: u64) -> Option<Self> {
        let Some(valid) = mask(N) else {
            return None;
        };
        if N == 0 || online & !valid != 0 {
            return None;
        }
        Some(Self {
            online,
            idle: 0,
            votes: [None; N],
        })
    }
    /// Current online processors.
    #[must_use]
    pub const fn online(&self) -> u64 {
        self.online
    }
    /// Online processors with an active vote.
    #[must_use]
    pub const fn idle(&self) -> u64 {
        self.idle
    }
    /// Replace online membership. Reject losing any active vote.
    #[must_use]
    pub fn set_online(&mut self, online: u64) -> bool {
        if online & !mask(N).unwrap_or(0) != 0 || self.idle & !online != 0 {
            return false;
        }
        self.online = online;
        true
    }
    /// Read an existing vote.
    #[inline]
    #[must_use]
    pub fn vote(&self, cpu: usize) -> Option<Vote> {
        self.votes.get(cpu).copied().flatten()
    }
    /// Publish once. Reject offline CPUs and duplicate votes.
    #[inline]
    #[must_use]
    pub fn enter(&mut self, cpu: usize, vote: Vote) -> bool {
        let Some(flag) = bit(cpu) else {
            return false;
        };
        if self.online & flag == 0 || self.idle & flag != 0 {
            return false;
        }
        self.votes[cpu] = Some(vote);
        self.idle |= flag;
        true
    }
    /// Remove one vote, returning the original request.
    #[inline]
    pub fn exit(&mut self, cpu: usize) -> Option<Vote> {
        let flag = bit(cpu)?;
        let old = self.votes.get_mut(cpu)?.take()?;
        self.idle &= !flag;
        Some(old)
    }
    /// Aggregate the online participants in one domain. Absent for
    /// an empty group or until all its online members have voted.
    #[inline]
    #[must_use]
    pub fn group(&self, members: u64) -> Option<Vote> {
        let mut pending = members & self.online;
        if pending == 0 || pending & !self.idle != 0 {
            return None;
        }
        let mut vote = Vote {
            level: u8::MAX,
            limits: Limits::ANY,
        };
        while pending != 0 {
            let i = pending.trailing_zeros() as usize;
            vote = vote.combine(self.votes[i]?);
            pending &= pending - 1;
        }
        Some(vote)
    }
}
