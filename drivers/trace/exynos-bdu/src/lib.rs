//! # halos-exynos-bdu
//!
//! Exynos bus debug unit (BDU) and TREX trace selector.
//!
//! ## Layers
//!
//! [`wire`] packs a 36-bit address, read/write bit and eight-bit path
//! into the two TREX formats. [`Controller`] programs one BDU and its
//! upstream trace point through a caller-provided [`syscon::Syscon`].
//!
//! ## Who owns what
//!
//! The host supplies an authorized BDU mapping, a TREX selector in
//! a system register bank and a reserved [`coresight::TraceId`]. It owns
//! the clock gates, funnels, embedded FIFO and trace memory. Supply the
//! mux and source index for the chosen TREX. No bus addresses are probed.
//!
//! ## Concurrency contract
//!
//! Serialize each controller with other users of the same selector and
//! the same trace path. This block has no host interrupt handler.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | trex_setup |
//! | configure | Config::image | trex_format_store, trex_bus_store |
//! | start | start | bdu_trace_en_store, bdu_setup |
//! | inspect | status | bdu_status_show |
//! | stop | stop, suspend | bdu_disable |
//! | recover | resume | bdu_trace_en_store |
//!
//! ## Wiring it into a kernel
//!
//! Enable downstream trace memory, FIFO and links first. Use the BDU
//! profiles on the dedicated sinks. If setup fails, retry stop to quiesce
//! any partially programmed trace point. Disable the source before
//! draining the path. Preserve the system register mapping across calls
//! and release the trace ID only after the last packet drains.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, State, Status};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use wire::{Config, Filter, Format, Image, Selector};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-bdu";
