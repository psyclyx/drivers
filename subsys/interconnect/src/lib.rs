//! Shared path requests in bytes per second.
//!
//! ## Layers
//!
//! [Path] is one consumer's binding to the fabric between two endpoints.
//! [Bandwidth] is the wire-independent demand. [OperatingPoints] and
//! [Vote] convert Linux devfreq-icc units at the interface boundary.
//!
//! ## Who owns what
//!
//! The platform binds client slots and endpoints. Providers own routing,
//! aggregation and transition order. Consumers supply a complete new vote.
//!
//! ## Concurrency contract
//!
//! Serialize access to the fabric with the external firmware transport.
//! On cancellation or error recover the provider before the next vote.
//!
//! ## Lifecycle
//!
//! After fabric handoff, replace a path request as needed and explicitly
//! withdraw it with [Bandwidth::ZERO] before releasing the slot.
#![no_std]
#![forbid(unsafe_code)]
use hw::{Diag, Sleep, error::BusError};
#[cfg(kani)]
mod proofs;
/// Diagnostic name.
pub const DEVICE: &str = "interconnect";
/// Traffic requirement in bytes per second.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Bandwidth {
    /// Sustained bandwidth.
    pub average: u64,
    /// Burst bandwidth.
    pub peak: u64,
}

impl Bandwidth {
    /// No traffic.
    pub const ZERO: Self = Self {
        average: 0,
        peak: 0,
    };
    /// Linux interconnect values are decimal kilobytes per second.
    pub const fn kbps(average: u32, peak: u32) -> Self {
        Self {
            average: average as u64 * 1000,
            peak: peak as u64 * 1000,
        }
    }
    /// Sustained traffic adds while coincident bursts use the maximum.
    #[must_use]
    pub fn checked_combine(self, other: Self) -> Option<Self> {
        Some(Self {
            average: self.average.checked_add(other.average)?,
            peak: self.peak.max(other.peak),
        })
    }
}
/// Directional traffic on a shared port, in bytes per second.
/// Linux `include/soc/google/bts.h` reports average reads, writes,
/// peak and real-time traffic separately for each hardware client.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Traffic {
    /// Sustained read throughput.
    pub read: u64,
    /// Sustained write throughput.
    pub write: u64,
    /// Peak traffic.
    pub peak: u64,
    /// Traffic with real-time deadlines.
    pub rt: u64,
}
impl Traffic {
    /// Release this client.
    pub const OFF: Self = Self {
        read: 0,
        write: 0,
        peak: 0,
        rt: 0,
    };
    /// Convert decimal kB/s to bytes/s.
    #[must_use]
    pub const fn kbps(read: u32, write: u32, peak: u32, rt: u32) -> Self {
        Self {
            read: read as u64 * 1000,
            write: write as u64 * 1000,
            peak: peak as u64 * 1000,
            rt: rt as u64 * 1000,
        }
    }
    /// Sum streams that may peak simultaneously on the same port.
    /// Return `None` if any component would wrap.
    #[must_use]
    pub fn checked_add(self, other: Self) -> Option<Self> {
        Some(Self {
            read: self.read.checked_add(other.read)?,
            write: self.write.checked_add(other.write)?,
            peak: self.peak.checked_add(other.peak)?,
            rt: self.rt.checked_add(other.rt)?,
        })
    }
}
/// Replace the bandwidth request on one bound path. The default
/// request carries average and peak rates. Directional providers
/// accept [`Traffic`] to preserve separate reads and writes.
pub trait Path<B: ?Sized = (), V = Bandwidth> {
    /// Underlying hardware or binding failure.
    type Error: BusError;
    /// Commit the requested rate. [Bandwidth::ZERO] or [Traffic::OFF] withdraws the vote.
    fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        bw: V,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>>;
}
/// A caller-supplied set of bandwidth vectors for a group of bound
/// paths, with a distinct key per operating point. A single
/// [`Path<B, [Bandwidth; N]>`](Path) implementation can commit the
/// vector as a unit. The caller keeps the order of paths fixed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Table<'a, K, const N: usize>(&'a [(K, [Bandwidth; N])]);

impl<'a, K: Ord + Copy, const N: usize> Table<'a, K, N> {
    /// Validate once. Rows must be nonempty with strictly increasing
    /// keys and at least one path.
    #[must_use]
    pub fn new(rows: &'a [(K, [Bandwidth; N])]) -> Option<Self> {
        (N != 0 && !rows.is_empty() && rows.windows(2).all(|w| w[0].0 < w[1].0))
            .then_some(Self(rows))
    }

    /// Look up one discrete mode. No fallback is implied.
    #[inline]
    #[must_use]
    pub fn exact(&self, key: K) -> Option<[Bandwidth; N]> {
        self.0
            .binary_search_by(|row| row.0.cmp(&key))
            .ok()
            .map(|i| self.0[i].1)
    }

    /// Select the first row whose threshold is at least `key`, or
    /// the highest row when the key exceeds all thresholds.
    /// linux: sdhci_msm_bus_get_vote_for_bw in sdhci-msm.c.
    #[inline]
    #[must_use]
    pub fn ceiling(&self, key: K) -> [Bandwidth; N] {
        let i = self.0.partition_point(|row| row.0 < key);
        self.0[i.min(self.0.len() - 1)].1
    }
}

/// A prevalidated devfreq operating point table in MiB/s.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OperatingPoints<'a>(&'a [u32]);
impl<'a> OperatingPoints<'a> {
    /// No table. The request passes through unchanged.
    pub const DIRECT: Self = Self(&[]);
    /// Bind a strictly increasing table. A zero entry is allowed.
    #[must_use]
    pub fn new(points: &'a [u32]) -> Option<Self> {
        points
            .windows(2)
            .all(|w| w[0] < w[1])
            .then_some(Self(points))
    }
    /// Round a peak up and clamp it to the highest available rate.
    /// linux: devfreq_recommended_opp with flags zero.
    #[inline]
    #[must_use]
    pub fn select(self, peak: u32) -> u32 {
        let i = self.0.partition_point(|v| *v < peak);
        self.0
            .get(i)
            .or_else(|| self.0.last())
            .copied()
            .unwrap_or(peak)
    }
}
/// Whole kB in a number of MiB.
const fn kilobytes(mib: u32) -> u64 {
    ((mib as u64) << 20) / 1000
}
/// Devfreq-icc governor request. Units are 2^20 bytes per second.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Vote {
    /// Sustained request, also called AB.
    pub average: u32,
    /// Instantaneous request, also called IB.
    pub peak: u32,
}
impl Vote {
    /// linux: drivers/devfreq/devfreq_icc.c icc_target, set_bw.
    /// The OPP applies to IB. Each quantity truncates to decimal kB/s
    /// before it reaches interconnect aggregation. Use [Bandwidth::ZERO]
    /// directly to release a path with a nonzero minimum OPP.
    #[inline]
    #[must_use]
    pub fn bandwidth(self, opps: OperatingPoints<'_>) -> Bandwidth {
        Bandwidth {
            average: kilobytes(self.average) * 1000,
            peak: kilobytes(opps.select(self.peak)) * 1000,
        }
    }
}
