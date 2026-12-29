//! # halos-qcom-rpmh-stats
//!
//! What the always-on processor counts: system sleep, DDR modes, votes,
//! and the clients that kept the system awake.
//!
//! ## Layers
//!
//! [`regs`] is the message RAM. [`Stats`] reads the counters and
//! [`Violators`] the log. Both ask for more through [`rpmh::aoss::Aoss`].
//! Residency over an interval is up to [`rpmh_stats::Record`].
//!
//! ## Who owns what
//!
//! The firmware writes both windows, this crate only reads. The answers to
//! messages share one place, so a [`Stats`] is borrowed until it has read
//! its answer.
//!
//! ## Concurrency contract
//!
//! One [`Stats`] for the window. Calls may be dropped and repeated.
//!
//! ## Lifecycle
//!
//! None: attach with [`Stats::new`] and [`Violators::new`] and read.
//!
//! ## Wiring it into a kernel
//!
//! Map both windows as device memory and hand in the AOSS mailbox. Times
//! are ticks of the architectural counter.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod stats;
pub mod violators;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use rpmh_stats::Record;
pub use stats::{Changes, CxVotes, Depth, Kind, Residency, Stats, Vote};
pub use violators::{Line, Log, Mode, Violators, Watch};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-rpmh-stats";
