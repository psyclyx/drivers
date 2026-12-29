//! # halos-gs-slc
//!
//! Google Tensor system cache partitioning and performance monitoring
//! over an eight-word ACPM service. Linux slc_acpm.c and slc_pmon.c.
//!
//! ## Layers
//!
//! [`wire`] defines the versioned messages. [`ctrl`] tracks partition
//! ownership, sizes and resize notifications. [`pmon`] implements PMON
//! event discovery, counter allocation and accumulator snapshots.
//!
//! ## Who owns what
//!
//! Firmware arbitrates the system cache. Clients supply virtual partition
//! IDs, allowed size bitmaps, priorities and memory attributes. The
//! platform applies the returned PBHA to its mappings and owns both
//! ACPM channels and the SLC_PMON shared buffer.
//!
//! ## Concurrency contract
//!
//! One worker serializes requests and dispatches size changes. Use
//! [`Controller::check`] after mutations and on asynchronous notifications.
//! Check a bounded number per pass, rescheduling until the queue is empty.
//! A lost reply to an ownership change is ambiguous. Reconcile with
//! firmware or reset the service before rebuilding the controller.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | slc_acpm_probe |
//! | handoff | `start` | slc_version_check |
//! | configure | `allocate` | slc_acpm_alloc |
//! | start | `enable` | slc_acpm_apply |
//! | run | `check`, `mutate` | slc_acpm_check, slc_acpm_mutate |
//! | stop | `disable`, `free`, `stop` | slc_acpm_free |
//! | recover | `after_reset`, `start` | discard invalidated firmware handles |
//!
//! ## Wiring it into a kernel
//!
//! Select the allocation granule from the SoC and attach the thermal
//! and DMA clients through the platform's cache policy. An interrupt on
//! the optional notification channel only schedules a check. Quiesce
//! clients before releasing a partition. Release PMON counters separately.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "gs-slc";
pub mod ctrl;
pub mod error;
pub mod pmon;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Controller, Partition, Resize, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Config, Granule, Version};
