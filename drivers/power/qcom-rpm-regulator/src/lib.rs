//! # halos-qcom-rpm-regulator
//!
//! Qualcomm SMD RPM regulator and railway votes.
//!
//! ## Layers
//!
//! [`params`] translates PMIC modes, voltage ranges, current thresholds
//! and resource keys. [`Controller`] aggregates votes over [`rpm::Rpm`].
//!
//! ## Who owns what
//!
//! One controller per physical resource. Assign a slot to each consumer.
//! The caller supplies constraints, enable time, load thresholds and
//! sequencing between dependent rails. The controller tracks committed
//! demands and firmware contexts. Votes are minima, not measured outputs.
//!
//! ## Concurrency contract
//!
//! Serialize edits through a unique mutable controller. Before sleep,
//! flush pending messages on a deferred RPM service. On cancellation
//! or RPC failure, drain the service or restart it and call `restore`.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux rpm-smd-regulator.c |
//! | --- | --- | --- |
//! | attach | `new` | rpm_vreg_resource_probe |
//! | configure | `stage` | rpm_regulator_device_probe |
//! | start | `start` | rpm_vreg_send_defaults |
//! | run | `set`, `remove` | rpm_vreg_aggregate_requests |
//! | recover | `restore` | send full requests |
//! | stop | `stop` | rpm_vreg_disable |
//!
//! ## Wiring it into a kernel
//!
//! Stage initial votes, then start after the RPM channel. Use `Both`
//! for normal requests and `Active` or `Sleep` for overrides. Update
//! a consumer's complete request to change several fields in one RPC.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod demand;
pub mod error;
pub mod level;
pub mod params;
pub use level::{Port, Preset};
#[cfg(kani)]
mod proofs;
pub use ctrl::{Config, Controller, State};
pub use error::{Error, Fault, Invalid, Result};
pub use params::{Generation, Key, Mode, Parameters, Request, Scope, Threshold, Type};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-rpm-regulator";
