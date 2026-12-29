//! # halos-qcom-cesta
//!
//! Display side of CESTA, the block that votes for the display clock and
//! the memory bandwidth in hardware. Every display path is one client with
//! an idle and a busy vote and changes between them by itself.
//!
//! ## Layers
//!
//! [`rate`] rounds clock rates and packs them. [`Voter`] keeps the demand of each
//! client, places its votes at the resource manager and sets up its state
//! machine. [`regs`] names the registers.
//!
//! ## Who owns what
//!
//! The controller owns the three windows. The caller lends the resource manager, an
//! [`rpmh::crm::Crm`], and a bandwidth [`Path`](interconnect::Path) with an idle and a busy
//! half for each client. The display engine writes the
//! [`Flush`](rpmh::crm::Flush) words this crate returns.
//!
//! ## Concurrency contract
//!
//! One writer. Frames of different clients may overlap, calls may not. A
//! dropped or failed call leaves the client in doubt, and its next frame
//! places all votes again.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Voter::new`] | sde_cesta_probe |
//! | configure | [`Voter::start`], [`Voter::hold`] | sde_cesta_resource_enable |
//! | run | [`Voter::begin`], [`Voter::settle`], [`Voter::complete`] | sde_encoder_begin_commit, sde_encoder_complete_commit |
//! | recover | [`Voter::recover`] | sde_cesta_reset_ctrl |
//! | stop | [`Voter::end`], [`Voter::stop`] | sde_cesta_resource_disable |
//!
//! ## Wiring it into a kernel
//!
//! Power the display and turn its branch clock on, start this block, and
//! hold a rate for register access before anything touches the display
//! engine. For each frame call `begin`, pass the flush to the display
//! path, submit the frame, wait for it and call `complete`.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod rate;
pub mod regs;
pub use ctrl::{CLIENTS, Mode, State, Status, Timeouts, Voter, Windows};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use rate::Demand;
/// Diagnostic name.
pub const DEVICE: &str = "qcom-cesta";
