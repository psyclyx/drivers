//! # halos-qcom-crm
//!
//! CESTA resource manager (CRM), version 3: a hardware arbiter that turns
//! the power states of the camera, the display and PCIe into clock levels
//! and bandwidth votes.
//!
//! ## Layers
//!
//! [`regs`] holds the three register layouts. [`Controller`] implements
//! [`rpmh::crm::Crm`] on top of them.
//!
//! ## Who owns what
//!
//! The controller owns the client registers of its block. Clock and
//! interconnect providers borrow it to place votes. The `crm_c` window is
//! shared with the clock controller and only read here.
//!
//! ## Concurrency contract
//!
//! One writer. A dropped or timed out vote may still take effect, and the
//! next call waits for it first. Votes of hardware clients are only kept
//! until [`Crm::apply`](rpmh::crm::Crm::apply).
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | |
//! | configure | [`Controller::start`] | crm_probe |
//! | run | [`Crm::vote`](rpmh::crm::Crm::vote), [`Crm::apply`](rpmh::crm::Crm::apply) | crm_write_perf_ol, crm_write_pwr_states |
//! | recover | [`Controller::restore`] | crm_restore_noirq |
//! | stop | vote zero and apply | |
//!
//! ## Wiring it into a kernel
//!
//! Map the six windows of the node as one range and keep the bus clock in
//! its `clocks` property on. Completions are polled: leave the interrupt
//! lines masked. The owner of a hardware client collects the votes of its
//! clocks and paths, then calls `apply` once.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use ctrl::{Config, Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-crm";
