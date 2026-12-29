//! # halos-qcom-mmrm
//!
//! Qualcomm multimedia resource manager: a budget for the peak current that
//! camera, video, vision and display clocks may draw together.
//!
//! No registers and no waiting. The platform asks the [`Ledger`] before it
//! raises one of these clocks and tells it after it lowered one.
//!
//! ## Layers
//!
//! [`current`] turns nominal power figures into milliamperes for every pair
//! of clock and rail corner. [`ledger`] adds them up. [`canoe`] holds the
//! figures of the phone.
//!
//! ## Who owns what
//!
//! The ledger owns the sums. The clock provider keeps the clocks, and the
//! platform moves both: act on [`Proposal::throttle`], commit, program.
#![no_std]
#![forbid(unsafe_code)]
pub mod canoe;
pub mod current;
pub mod error;
pub mod ledger;
#[cfg(kani)]
mod proofs;
pub use canoe::{CANOE, Domain, Platform, Row};
pub use current::{Corner, Profile};
pub use error::{Error, Invalid, Result};
pub use ledger::{Change, Client, Ledger, Priority, Proposal, Request, Voter};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-mmrm";
