//! # halos-qcom-rpmh-rsc
//!
//! Qualcomm resource state coordinator (RSC): votes for clocks, rails and
//! buses through trigger command sets (TCS).
//!
//! ## Layers
//!
//! [`tcs`] divides the TCSes and assigns command slots. [`Controller`]
//! sends requests, keeps the sleep and wake votes and writes them out. It
//! implements [`rpmh::Rpmh`] and [`rpmh::FastPath`]. [`regs::Layout`]
//! covers block versions 2 and 3.
//!
//! ## Who owns what
//!
//! The caller maps one DRV window and passes the numbers of its device
//! tree node in [`Config`]. Resource addresses come from `cmd-db`. The
//! controller keeps the last sleep and wake value of up to `R` resources
//! and one batch of up to `B` commands per set.
//!
//! ## Concurrency contract
//!
//! One owner sends requests. The interrupt line may be served in two ways.
//! With [`Controller::submit`] and [`Controller::poll`] the handler calls
//! [`IrqHandle::take_irq`] and the owner applies the result. While
//! [`rpmh::Rpmh::write`] waits, the handler only masks the line and wakes
//! it. A dropped request stays in its TCS until it completes, and nothing
//! for the same resource is sent before that.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | rpmh_rsc_probe |
//! | configure | [`Controller::start`] | rpmh_probe_tcs_config |
//! | run | [`rpmh::Rpmh`], [`rpmh::FastPath`] | rpmh_write, rpmh_update_fast_path |
//! | suspend | [`Controller::flush`] | rpmh_rsc_pd_callback |
//! | recover | [`Controller::restore`] | rpmh_rsc_restore_noirq |
//! | stop | [`Controller::stop`] | |
//!
//! ## Wiring it into a kernel
//!
//! Start the application RSC before any clock, regulator or interconnect
//! provider and lend it to them as the bus argument of their requests.
//! Call [`Controller::flush`] from the last processor on its way down and
//! refuse to sleep if it fails. The camera RSC only takes sleep and wake
//! votes: flush it after each change, once [`Controller::hardware`] has
//! given it to the camera.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod tcs;
pub use ctrl::{Config, Controller, Detected, Irq, IrqHandle, State, Ticket, Timeouts};
pub use error::{Error, Invalid, Result, Unsupported, Wait};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-rpmh-rsc";
