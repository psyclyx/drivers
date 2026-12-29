//! # halos-qcom-sleep-stats
//!
//! Qualcomm subsystem sleep accounting from SMEM. Acquire remote
//! residency counters around a common timer read, include open sleep
//! intervals and compute deltas within one firmware generation.
//!
//! ## Layers
//!
//! [`rpmh_stats`] decodes the 32-byte record and computes differences.
//! [`stable`] acquires one record. [`Controller`] samples several records
//! at a single counter value and publishes complete batches.
//!
//! ## Who owns what
//!
//! The host looks up SMEM items, supplies the shared DMA mapping,
//! a synchronized architectural counter read and caller-sized
//! [`Slot`] storage. Records belong to the remote processors. This
//! library performs read-only DMA synchronization.
//!
//! ## Concurrency contract
//!
//! Serialize collection with mapping changes and processor restarts.
//! Consecutive reads detect changes during a scan. The hardware format
//! has no sequence lock, so the host must provide the producer's memory
//! ordering guarantees. Cancelled waits leave the last complete batch
//! unchanged.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Bind | [`Controller::new`] | stats_data_open |
//! | Resolve mapping | [`Controller::start`] | qcom_smem_get |
//! | Sample | [`Controller::collect`] | subsystem_sleep_stats |
//! | Discard baseline | [`Controller::invalidate`] | processor restart |
//! | Unbind | [`Controller::stop`] | stats_data_release |
//!
//! ## Wiring it into a kernel
//!
//! Select a partition and item for each subsystem. Populate bindings
//! from verified offsets and unpadded lengths for a single SMEM mapping.
//! Pass the matching free-running timer frequency when constructing a
//! controller. Call [`Controller::collect`] during the observation period.
//! Invalidate affected baselines before a processor starts again.
//! See drivers/soc/qcom/subsystem_sleep_stats.c and rpmh_master_stat.c.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-sleep-stats";
mod collect;
pub mod error;
#[cfg(kani)]
mod proofs;
pub use collect::{Controller, stable};
use core::time::Duration;
pub use error::{Error, Fault, Invalid, Result, Wait};
use hw::{
    Bound,
    time::{ms, us},
};
pub use rpmh_stats::{BYTES, Interval, Observation, Record, duration};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Waiting for a mapping.
    Attached,
    /// Collecting coherent batches.
    Running,
    /// The old mapping has been detached.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Stopped => Stopped,
    }
}
/// Counter and sampling policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Common architectural counter frequency in Hz.
    pub frequency: u64,
    /// Maximum wait for two equal scans.
    pub stable: Bound,
}

impl Config {
    /// Configure the host timer frequency and a bounded scan interval.
    pub const fn new(frequency: u64) -> Self {
        Self {
            frequency,
            stable: Bound::new(ms(4), us(50)),
        }
    }
}
/// SMEM identity within one generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Source {
    /// Host number for a private partition, None for the global heap.
    pub partition: Option<u16>,
    /// SMEM item number.
    pub item: u16,
}

/// One discovered SMEM payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Binding {
    /// Subsystem item.
    pub source: Source,
    /// Byte offset of the item in the shared mapping.
    pub offset: usize,
    /// Verified payload length excluding allocator padding.
    pub len: usize,
}

impl Binding {
    /// Check the complete payload and minimum record extent.
    pub const fn fits(self, bytes: usize) -> bool {
        self.len >= BYTES && self.offset <= bytes && self.len <= bytes - self.offset
    }
    /// Compare record locations independently of the partition number.
    pub const fn overlaps(self, other: Self) -> bool {
        self.offset.abs_diff(other.offset) < BYTES
    }
}
/// Continuity of a sample relative to its predecessor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Change {
    /// First sample in this generation.
    Baseline,
    /// Same tick and observation.
    Repeated,
    /// Valid measured interval.
    Period(Interval),
    /// Counter, version or residency history changed unexpectedly.
    Discontinuity,
}

impl Change {
    /// Interpret two observations. Never infer a wraparound duration.
    pub fn between(previous: Option<Observation>, current: Observation) -> Self {
        let Some(old) = previous else {
            return Self::Baseline;
        };
        if current == old {
            return Self::Repeated;
        }
        current.since(old).map_or(Self::Discontinuity, Self::Period)
    }
}
/// One committed subsystem observation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Raw firmware data.
    pub record: Record,
    /// Timer-aligned residency including a current sleep period.
    pub observation: Observation,
    /// Total sleep time in this observation.
    pub total: Duration,
    /// Change since the preceding committed sample.
    pub change: Change,
}

/// Caller-owned state for one SMEM item.
#[derive(Clone, Copy, Debug)]
pub struct Slot {
    binding: Binding,
    sample: Option<Sample>,
    candidate: Option<Record>,
    prepared: Option<Sample>,
}
impl Slot {
    /// Create an empty measurement slot.
    pub const fn new(binding: Binding) -> Self {
        Self {
            binding,
            sample: None,
            candidate: None,
            prepared: None,
        }
    }
    /// Current item binding.
    pub const fn binding(&self) -> Binding {
        self.binding
    }
    /// Most recent completed batch, if still in this processor generation.
    pub const fn sample(&self) -> Option<Sample> {
        self.sample
    }
}
