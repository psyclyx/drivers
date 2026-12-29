//! # halos-qcom-rpmhcc
//!
//! Qualcomm RPMh clocks: the crystal oscillator, the PMIC clock buffers and
//! the IP accelerator clock, with the bindings of `qcom,canoe-rpmh-clk`.
//!
//! ## Layers
//!
//! [`clocks`] maps bindings to resources and requests to register values.
//! [`Controller`] implements [`clock::Provider`] over any [`rpmh::Rpmh`].
//! Use [`clock::Manager`] to share one binding.
//!
//! ## Who owns what
//!
//! The caller lends the RSC and the command database. The controller owns
//! the votes of all its resources: nothing else may vote for them.
//!
//! ## Concurrency contract
//!
//! One writer. A failed or cancelled request may still have taken effect.
//! The controller then refuses requests until [`Controller::restore`].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | |
//! | configure | [`Controller::start`] | clk_rpmh_probe |
//! | run | [`Controller::set`] | clk_rpmh_prepare, clk_rpmh_bcm_set_rate |
//! | recover | [`Controller::restore`] | |
//! | stop | release every binding | clk_rpmh_unprepare |
//!
//! ## Wiring it into a kernel
//!
//! Start after the RSC. Request the oscillator before other providers use
//! it. Bindings marked active-only stop holding their clock when the
//! processors sleep, which takes a flush of the RSC.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod clocks;
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub use clocks::{Clock, Output, Votes};
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-rpmhcc";
