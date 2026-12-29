//! # halos-gs-boot-metrics
//!
//! Google SoC firmware boot, suspend and resume timestamps.
//!
//! ## Layers
//!
//! [`Controller`] reads the non-secure SRAM record using [`regs`].
//! [`wire`] decodes the event tags and timestamp arithmetic. [`Snapshot`]
//! retains raw entries for additional boot-loader events.
//!
//! ## Who owns what
//!
//! The caller maps the non-secure SRAM and supplies the record offset.
//! Firmware owns the header and every entry. The reader issues no writes.
//!
//! ## Concurrency contract
//!
//! Share readers if the mapping permits. Take a snapshot after firmware
//! has finished the transition. A different second read yields
//! [`Fault::Changed`]. There is no producer sequence lock or interrupt.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | Controller::new | boot_metrics_probe |
//! | run | snapshot, find | boot_metrics_get |
//! | report | suspend, resume | suspend_attrs, resume_attrs |
//! | stop | drop reader | release SRAM mapping |
//!
//! ## Wiring it into a kernel
//!
//! Select the resume path and timestamp convention used by the firmware
//! consumer. Supplying the wrong clock frequency only affects conversion
//! to time units, which is left to the caller.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Snapshot};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Data, Interval, Mark, Record, Resume, Route, Suspend, Timestamp};
/// Diagnostic name.
pub const DEVICE: &str = "gs-boot-metrics";
