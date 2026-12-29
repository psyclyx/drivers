//! # halos-exynos-bts
//!
//! Google Tensor and Exynos Bus Traffic Shaper.
//!
//! ## Layers
//!
//! [`Controller`] programs one register bank. [`Scenarios`] arbitrates
//! priorities independently of power state. [`vote`] combines client
//! bandwidth and [`Governor`] sends clock demands through [`clock::Provider`].
//!
//! ## Who owns what
//!
//! The platform supplies the bank type, domain notifications, scenarios,
//! NoC attachment and frequency map. Each controller keeps the desired
//! scenario and latency while unpowered. The governor owns client slots
//! and needs two exclusive clock votes, usually a [`clock::Manager`] port.
//!
//! ## Concurrency contract
//!
//! Serialize a bank and its scenario updates across power transitions.
//! Update minimum rates before submitting new traffic. Recover a failed
//! clock provider, then call [`Governor::restore`] after a failed or dropped
//! update. This device does not produce interrupts or DMA.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | exynos_bts_probe |
//! | configure | `start` | bts_initialize |
//! | run | `select`, `set_vc` | bts_set, set_int_vc |
//! | run | `Governor::set` | bts_update_bw |
//! | stop | `suspend`, `Governor::stop` | bts_pd_sync, bts_remove |
//! | recover | `start`, `Governor::restore` | exynos_bts_syscore_resume |
//!
//! ## Wiring it into a kernel
//!
//! Map just the blocks provided by the platform. Call `start` only after
//! power-up. Propagate the top scenario and any read latency bound with
//! `select`. Call `suspend` before power loss, then `start` to replay.
//! Bandwidth uses bytes per second. Firmware tables use kHz.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod vote;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use vote::{Bandwidth, Governor, Plan};
pub use wire::{Config, Ip, Latency, Limits, Pair, Scenarios, Sci, Urgent};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-bts";
