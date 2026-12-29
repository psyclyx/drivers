//! # halos-qcom-rpmcc
//!
//! Qualcomm RPM-managed clocks and XO buffers, Holi register bindings.
//!
//! ## Layers
//!
//! [`clocks`] maps provider IDs to resource instances and converts rates
//! to active and sleep votes. [`Controller`] implements [`clock::Provider`]
//! over [`rpm::Rpm`]. Use [`clock::Manager`] to share a logical clock.
//!
//! ## Who owns what
//!
//! Supply the RPM adapter when updating a clock. The driver owns both
//! peers of each physical resource and records each acknowledged change.
//! The caller owns all dependencies between clock consumers.
//!
//! ## Concurrency contract
//!
//! One writer per physical resource. A sleep vote can be buffered by
//! the RPM adapter. Flush that adapter before platform suspend. If a
//! request is interrupted or fails, finish or reset the transport, then
//! recover the driver before accepting further changes.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux clk-smd-rpm.c |
//! | --- | --- | --- |
//! | attach | `new` | rpm_smd_clk_probe |
//! | handoff | `start` | clk_vote_bimc, clk_smd_rpm_handoff |
//! | configure | `start` | clk_smd_rpm_enable_scaling |
//! | run | `request`, `sync` | prepare, unprepare, set_rate |
//! | stop | `stop` | unprepare |
//! | recover | `restore` | replay confirmed votes |
//!
//! ## Wiring it into a kernel
//!
//! Start once per RPM endpoint. Claim boot-critical clocks, then call
//! `sync` to retire temporary handoff votes. The level read back by
//! `votes` is a requested minimum. Actual rounding is up to firmware.
#![no_std]
#![forbid(unsafe_code)]
pub mod clocks;
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub use clocks::{Clock, Kind, Output, Votes};
pub use ctrl::{Config, Controller, State};
pub use error::{Error, Fault, Invalid, Result};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-rpmcc";
