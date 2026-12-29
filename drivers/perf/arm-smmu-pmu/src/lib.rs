//! # halos-arm-smmu-pmu
//!
//! Performance counters of an Arm SMMUv2, and the statistics that Qualcomm's
//! version keeps of its caches and page table walks.
//!
//! ## Layers
//!
//! [`wire`] has the counter layout, event numbers and statistics.
//! [`Controller`] runs the programmable counters and [`Statistics`] the
//! fixed ones.
//!
//! ## Who owns what
//!
//! The SMMU driver owns the SMMU. Of its registers these two objects need
//! the two windows of the `arm,smmu-pmu` node only. The caller keeps the SMMU
//! powered and clocked, for the one of the GPU by keeping the GPU on, and
//! provides the secure monitor for the statistics.
//!
//! ## Concurrency contract
//!
//! One owner per object. [`Controller`] is synchronous and may be called from
//! the overflow interrupt with interrupts masked elsewhere. The SM8850
//! connects no such interrupt, so poll. The statistics of an SMMU have one
//! switch, so make only one [`Statistics`] for it.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | smmu_pmu_probe |
//! | run | start, open | smmu_pmu_reset, smmu_pmu_event_start |
//! | sample | read, poll, sample | smmu_pmu_event_update |
//! | irq | service | smmu_pmu_handle_irq |
//! | suspend | pause, lost, resume | none |
//! | stop | close, stop | smmu_pmu_event_stop, smmu_pmu_shutdown |
//!
//! ## Wiring it into a kernel
//!
//! Map both windows. Start the counters while the SMMU has power, open events
//! on a group and read them. Set a timer that calls [`Controller::poll`]
//! and [`Statistics::sample`] before a 32-bit count can wrap, which at 1 GHz
//! takes four seconds. Call [`Controller::pause`] before the SMMU loses power
//! and [`Controller::resume`] afterwards.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod statistics;
pub mod wire;
pub use ctrl::{Controller, Id, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use statistics::{Phase, Statistics};
pub use wire::{Layout, Stat, event};
/// Diagnostic name.
pub const DEVICE: &str = "arm-smmu-pmu";
