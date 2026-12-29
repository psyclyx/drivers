//! # halos-qcom-icc
//!
//! Qualcomm Holi RPM interconnect provider.
//!
//! ## Layers
//!
//! [`holi`] describes the six networks, [`route`] resolves paths, [`vote`]
//! combines traffic and [`qos`] configures the local arbiters.
//! [`Controller`] orders the resulting clock and bandwidth updates.
//!
//! ## Who owns what
//!
//! Supply BIMC and System NoC register windows and independent client
//! slots. The platform supplies utilization and keepalive policy. All
//! bandwidth quantities use bytes per second. Use the same RPM transport
//! for the clock provider and bandwidth votes.
//!
//! ## Concurrency contract
//!
//! Serialize edits through the controller. Hold the auxiliary QoS
//! clocks across startup and recovery. Drain deferred sleep requests
//! before suspend. If a transfer fails or is cancelled, recover the
//! RPM transport and clock provider, then call `restore`.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | holi.c qnoc_probe |
//! | configure | `start` | qcom_icc_set_qos |
//! | run | `set`, `apply` | qcom_icc_rpm_aggregate, qcom_icc_rpm_set |
//! | handoff | `sync` | qnoc_sync_state |
//! | stop | `stop` | qnoc_remove |
//!
//! ## Wiring it into a kernel
//!
//! Reserve a clock consumer using [`clock::Manager`]. Supply its port
//! along with an [`rpm::Rpm`] endpoint to each operation. Use
//! [`route::Path::new`] with the endpoints from [`holi`]. After boot
//! consumers submit their paths, call `sync` before releasing boot votes.
#![no_std]
#![forbid(unsafe_code)]
mod batch;
pub mod ctrl;
pub mod error;
pub mod holi;
#[cfg(kani)]
mod proofs;
pub mod qos;
pub mod regs;
pub mod route;
pub mod vote;
pub use batch::{Binding, Ports};
pub use ctrl::{Controller, Port, State};
pub use error::{Error, Fault, Invalid, Result};
pub use route::{Fabric, Id, Node, Path};
pub use vote::{Bandwidth, Config, Edit, Plan, Policy, Request};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-icc";
