//! # halos-qcom-rng
//!
//! Qualcomm MSM hardware random source with a 16-word FIFO.
//!
//! ## Layers
//!
//! [`Controller`] separates direct FIFO reads from the optional
//! configuration block. [`wire`] holds the enable masks, word sizing,
//! and the Linux interconnect requests.
//!
//! ## Who owns what
//!
//! The caller owns the key manager clock, interconnect votes and
//! exclusive FIFO access. Select [`Config::HOLI`] for the restricted
//! interface. Do not map or access configuration registers there.
//! The kernel owns health testing, conditioning and entropy accounting.
//!
//! ## Concurrency contract
//!
//! Serialize all consumers because a data register read consumes a
//! word. The hardware is polled. Cancelling a read may have consumed
//! words and filled part of the output. Discard the destination on
//! cancellation or error.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | msm_rng_probe |
//! | start | start | msm_rng_enable_hw |
//! | run | try_read, read | msm_rng_direct_read, msm_rng_read |
//! | run | fill | qrng_get_random |
//! | suspend | stop, start | release and restore the clock vote |
//! | stop | stop | msm_rng_remove |
//! | recover | stop | restore configuration after an interrupted start |
//!
//! ## Wiring it into a kernel
//!
//! Enable the bus path and clock before using MMIO and hold them across
//! each read. A short read returns the initialized whole-word prefix.
//! Use `fill` when all bytes are required. It discards any unused portion
//! of the last word. Stop before handing a configured source back.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Access, Config, Controller, Detected, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-rng";
