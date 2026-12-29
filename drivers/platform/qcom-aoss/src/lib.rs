//! # halos-qcom-aoss
//!
//! Mailbox to the always-on subsystem (AOSS), protocol QMP.
//!
//! ## Layers
//!
//! [`regs`] is the descriptor in message RAM. [`Controller`] opens the
//! channel and implements [`rpmh::aoss::Aoss`]. [`DebugClock`] is a
//! [`Provider`](::clock::Provider) on top of any such channel.
//!
//! ## Who owns what
//!
//! The controller owns our half of the descriptor and the message area.
//! The doorbell comes from the IPCC driver.
//!
//! ## Concurrency contract
//!
//! One writer. A dropped message may still be taken: the next call waits
//! for that first. Drop a call and repeat it only if the message may
//! arrive twice.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | |
//! | configure | [`Controller::start`] | qmp_open |
//! | run | [`rpmh::aoss::Aoss`] | qmp_send |
//! | suspend | [`Controller::suspend`], [`Controller::start`] | aoss_qmp_mbox_suspend_noirq |
//! | stop | [`Controller::stop`] | qmp_close |
//!
//! ## Wiring it into a kernel
//!
//! Start IPCC, take the doorbell for client 0, signal 0, and map the
//! message RAM as device memory. Answers are polled: the receive route
//! can stay masked.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod clock;
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use crate::clock::DebugClock;
pub use ctrl::{Config, Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-aoss";
