//! # halos-google-bcl
//!
//! Google battery current limiter for the ZumaPro divider banks.
//!
//! ## Layers
//!
//! [`ctrl`] owns one clock-divider bank, including power transitions.
//! [`warning`] decodes PMIC warnings and filtered meter readings.
//! [`governor`] maintains clock caps during mitigation and a staged release.
//! [`regs`] describes MMIO, PMU state and the cluster dispatch registers.
//!
//! ## Who owns what
//!
//! The kernel maps one bank at a time and supplies a PMU [`syscon::Syscon`],
//! a [`clock::Provider`] for upper limits and the electrical profiles.
//! Keep the PMIC GPIOs, thresholds and physical interrupt routing with
//! their owners. The limiter consumes sampled assertions and time stamps.
//!
//! ## Concurrency contract
//!
//! Serialize each bank with domain power transitions. Hold a power
//! reference until the final status read. Call the governor from one
//! worker after masking and sampling the source interrupts. Preserve
//! the governor across failed and cancelled clock updates.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [Controller::new] | google_bcl_init_instruction |
//! | handoff | [Controller::start] | google_bcl_clk_div, google_init_ratio |
//! | run | [Governor::assert], [Governor::sync] | google_irq_triggered_work, google_bcl_qos_update |
//! | run | [Governor::sample], [Governor::advance] | google_warn_work, google_bcl_qos_release |
//! | suspend | [Controller::suspend] | cluster power-down |
//! | resume | [Controller::resume] | bcl_dev_cpu_notifier, google_init_ratio |
//! | stop | [Governor::stop], [Controller::stop] | google_bcl_remove_qos, remove |
//! | recover | [Controller::resume], [Governor::sync] | replay pending changes |
//!
//! ## Wiring it into a kernel
//!
//! Program the PMIC detectors before enabling warning interrupts. On an
//! edge, post all asserted warnings, reconcile caps and resample the
//! physical level at the returned deadline. Handle the overcurrent
//! deadline on a separate wake-capable timer. Restore all clock votes
//! before removing the driver.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod governor;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod warning;
pub use ctrl::{Cluster, Controller, Domain, Profile, Ratios, State};
pub use error::{Error, Fault, Invalid, Result};
pub use governor::{Config, Governor, Limits, Severity, Timeouts};
pub use warning::{Warnings, Zone};
/// Diagnostic name.
pub const DEVICE: &str = "google-bcl";
