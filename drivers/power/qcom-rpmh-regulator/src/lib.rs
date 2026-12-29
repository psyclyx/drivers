//! # halos-qcom-rpmh-regulator
//!
//! Qualcomm RPMh rails: shared rails with voltage corners (ARC), PMIC
//! regulators with a voltage and a mode (VRM), load switches (XOB) and
//! PMIC sequences (PBS).
//!
//! ## Layers
//!
//! [`rail`] describes a rail and turns a demand into register values.
//! [`Controller`] combines the clients of one rail and sends what changed
//! over any [`rpmh::Rpmh`]. [`Port`] is one client: a [`regulator::Level`]
//! on ARC rails and a [`regulator::demand::Consumer`] on the others.
//! [`sm8850`] lists the rails of the phone.
//!
//! ## Who owns what
//!
//! One controller per rail owns all votes for its address. The caller
//! lends the RSC with each request and gives every consumer its own slot.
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
//! | attach | [`rail::Bound::new`], [`Controller::new`] | rpmh_regulator_probe |
//! | configure | [`Controller::start`] | qcom,send-defaults |
//! | run | [`Controller::port`] | rpmh_regulator_send_aggregate_requests |
//! | recover | [`Controller::restore`] | |
//! | stop | withdraw every client | rpmh_regulator_disable |
//!
//! ## Wiring it into a kernel
//!
//! Bind the rails after the RSC has started. Give the rails that were on
//! at boot a client that holds them until every driver has made its own
//! request, as the Linux proxy consumer does. Supplies are not followed:
//! enable `gmxc.lvl` before `gfx.lvl` and so on in the sequence of the
//! consumer.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod rail;
pub mod sm8850;
pub use ctrl::{Controller, Port, Scope, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use rail::{Bound, Class, Kind, Mode, Rail, Registers, Vrm};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-rpmh-regulator";
