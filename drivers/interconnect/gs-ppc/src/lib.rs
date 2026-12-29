//! # halos-gs-ppc
//!
//! Zuma bus performance counters and adaptive memory clock requests.
//!
//! ## Layers
//!
//! [Controller] freezes all PPC banks for one sample. [wire] selects
//! the busiest channel in each group. [Governor] converts measurements
//! to a memory and interconnect plan for [clock::Pair].
//!
//! ## Who owns what
//!
//! The host provides ordered register windows, positive bank counts for
//! each group and monotonic timestamps. Supply a separate clock manager
//! port for the governor. The caller owns power, timers and QoS limits.
//!
//! ## Concurrency contract
//!
//! Sample from one worker. Keep the control and counter windows
//! accessible while running. No interrupt handling or waits on this block.
//! The interval must be short enough to avoid a whole counter wrap.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | exynos_devfreq_probe |
//! | handoff | start | exynos_devfreq_um_init |
//! | sample | sample | exynos_devfreq_get_dev_status |
//! | run | Governor::update | update_load |
//! | suspend | suspend, resume | exynos_devfreq_um_exit, exynos_devfreq_um_init |
//! | recover | stop, start | reset PPC and restore counters |
//! | stop | stop | exynos_devfreq_um_exit |
//!
//! ## Wiring it into a kernel
//!
//! Enable clocks and power first, then call [Controller::start].
//! Supply the observed memory clock in kHz at each [Governor::update].
//! Rate changes begin a new load history. Use [clock::Pair::restore]
//! after provider recovery, and release clock requests before power-off.
//! A control register of all ones signals removal. Counter payloads
//! can use every bit pattern.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod governor;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, State};
pub use error::{Error, Fault, Invalid, Result};
pub use governor::{Decision, Delay, Governor, Limits, Point, Policy, Request, Tuning};
pub use wire::{Channel, Counts, Sample};
/// Diagnostic name.
pub const DEVICE: &str = "gs-ppc";
