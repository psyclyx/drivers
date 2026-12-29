//! # halos-qcom-ce-power
//!
//! Qualcomm crypto engine resource votes. Use independent consumers for
//! the host engine and the secure engine, including when both clocks
//! resolve to the same RPM resource.
//!
//! ## Layers
//!
//! [`plan`] resolves aliases and orders provider requests. [`Controller`]
//! tracks clients, idle deadlines and partially committed transitions.
//! The clock and interconnect providers own register or firmware access.
//!
//! ## Who owns what
//!
//! The caller supplies clock IDs, frequency policy, path bindings,
//! startup and recovery of the providers. Each [`Client`] represents one
//! independent live user. The platform owns authorization and DMA.
//!
//! ## Concurrency contract
//!
//! Keep a single owner per resource plan. Serialize provider access.
//! Finish each pending transition before admitting new work. An interrupted
//! call preserves uncertain grants in the controller. Recover the underlying
//! transport and providers before [`Controller::recover`].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | __qce_init_clk |
//! | Start | [`Controller::acquire`] | qcedev_ce_high_bw_req, qseecom_set_bandwidth |
//! | Configure | [`Controller::clock`], [`Controller::path`] | qcedev_control_clocks |
//! | Idle | [`Controller::release`], [`Controller::tick`] | qseecom_bw_inactive_req_work |
//! | Stop | [`Controller::stop`] | qce_disable_clk |
//! | Recover | [`Controller::recover`] | clk unwind paths |
//!
//! ## Wiring it into a kernel
//!
//! Check [`Controller::pending`] after each request. Execute a clock or path
//! operation as indicated, using a fresh binding to the same logical
//! provider each time. Check [`Controller::ready`] before touching the
//! engine. Keep the claim across all DMA, firmware and callback activity.
//! Withdraw it only after the corresponding hardware is quiescent.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-ce-power";
pub mod ctrl;
pub mod error;
pub mod plan;
#[cfg(kani)]
mod proofs;
pub use ctrl::{Client, Controller, Recovery, State};
pub use error::{Error, Fault, Invalid, Result};
pub use plan::{Clock, Clocks, Config, Line, Order, Timeouts, Vote};
