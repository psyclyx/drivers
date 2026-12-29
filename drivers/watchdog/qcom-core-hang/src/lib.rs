//! # halos-qcom-core-hang
//!
//! Qualcomm core hang detector. The monitor observes a selected PMU
//! event for each core with a firmware-protected threshold.
//!
//! ## Layers
//!
//! [regs] describes physical register pairs and control fields.
//! [Controller] programs them over [scm::io].
//!
//! ## Who owns what
//!
//! Supply [Config] with per-CPU physical addresses and exclusive register
//! ownership. Keep firmware callable through [Controller::stop]. The host
//! owns PMU routing, thresholds and any system response to a detected hang.
//!
//! ## Concurrency contract
//!
//! Serialize operations on the controller and the SCM transport. A lost
//! acknowledgement or cancellation leaves the requested settings available
//! to [Controller::recover]. Application across CPUs is sequential.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | Controller::new | msm_hang_detect_probe |
//! | handoff | Controller::start | show_threshold, show_enable |
//! | configure | Controller::apply | store_threshold, store_pmu_event_sel, store_enable |
//! | recover | Controller::recover | reconcile per-CPU settings |
//! | stop | Controller::stop | msm_hang_detect_remove and restore inherited state |
//!
//! ## Wiring it into a kernel
//!
//! Pass a [Registers] pair for each participating CPU and `None` for
//! absent cores. Start observes firmware settings without changing them.
//! Apply [Change] to all participating CPUs at once. After power loss,
//! recover to the last request while the CPUs are accessible. On detach
//! restore original settings before releasing the register resources.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use ctrl::{Config, Controller, State};
pub use error::{Error, Fault, Invalid, Result};
pub use regs::{Change, Registers, Settings};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-core-hang";
