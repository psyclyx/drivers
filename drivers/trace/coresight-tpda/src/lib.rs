//! # halos-coresight-tpda
//!
//! CoreSight Trace, Profiling and Diagnostics Aggregator.
//!
//! ## Layers
//!
//! [`Format`] defines the element widths on one input. [`Config`]
//! describes the connected ports and shared ATB settings. [`Controller`]
//! owns the component and counts paths with [`coresight::Ports`].
//!
//! ## Who owns what
//!
//! The host connects TPDM outputs to TPDA inputs, supplies each input's
//! widths and reserves the common trace ID. Give each aggregator an
//! authorized 4 KiB register mapping. The host also owns power and clocks.
//!
//! ## Concurrency contract
//!
//! Serialize all sessions on the same aggregator. Acquire a reference
//! for each path before starting its monitor. Stop the monitor before
//! releasing its reference. There is no driver-owned interrupt.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new, identify | tpda_probe, tpda_parse_of_data |
//! | configure | start | tpda_init_default_data |
//! | run | acquire, flush, flush_status | tpda_enable, port_flush_req_store |
//! | stop | release, suspend, stop | tpda_disable |
//! | recover | resume | __tpda_enable_pre_port, __tpda_enable_post_port |
//!
//! ## Wiring it into a kernel
//!
//! Start downstream links before the aggregator. The first active port
//! programs synchronization and optional frequency reporting. Keep the
//! trace ID allocated until the downstream stream drains. Flush requests
//! are nonblocking. The host observes hardware-specific completion status
//! before removing a route. Suspend retains counts and closes all ports.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Combined, Config, Flush, Format, Mode, Part, Status, Width};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-tpda";
