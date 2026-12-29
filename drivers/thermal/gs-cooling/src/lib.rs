//! # halos-gs-cooling
//!
//! Exynos CPU, image signal processor and Google accelerator cooling devices.
//!
//! ## Layers
//!
//! [Controller] turns a CPU state into frequency caps. [power] calculates
//! static and dynamic power in milliwatts. [isp] maps unique camera frame
//! rates to cooling states. [gcip] combines accelerator cooling votes.
//! Linux exynos_cpu_cooling.c and isp_cooling.c.
//!
//! ## Who owns what
//!
//! The caller provides calibrated descending clock points, the sibling
//! count and any frequency constraints. Supply a dedicated clock manager
//! port for the thermal client. The host selects the active profile,
//! feeds idle times and applies frame-rate notifications.
//!
//! ## Concurrency contract
//!
//! Run updates in a serialized thermal worker. No hard IRQ path. A vote
//! can reach the provider before its future completes. Recover the provider
//! and its clock manager before restoring a partial change.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | Controller::new | exynos_cpufreq_cooling_register |
//! | start | start | initialize cooling state |
//! | sample | power::Power::requested | cpufreq_get_requested_power |
//! | run | thermal::Cooling::cool | cpufreq_set_cur_state |
//! | recover | Controller::restore | replay accepted caps |
//! | stop | Controller::stop | remove frequency requests |
//!
//! ## Wiring it into a kernel
//!
//! Use [thermal::Connection] with a [clock::Provider] of [clock::Ceiling]
//! votes. The CPU cap precedes tighter DSU and BCI limits. When relaxing
//! limits, lift the fabric caps first. Core, DSU and bus IDs must be
//! distinct. State zero releases this client's limits.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod gcip;
pub mod isp;
pub mod power;
#[cfg(kani)]
mod proofs;
pub use ctrl::{Config, Constraint, Controller, Link, State};
pub use error::{Error, Fault, Invalid, Result};
pub use power::Levels;
/// Diagnostic name.
pub const DEVICE: &str = "gs-cooling";
