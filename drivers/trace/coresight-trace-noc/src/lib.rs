//! # halos-coresight-trace-noc
//!
//! Trace NoCs, the links that merge trace of several sources on newer
//! Qualcomm processors.
//!
//! ## Layers
//!
//! [`regs`] has the registers and [`wire`] the control fields of both
//! versions. [`Controller`] counts the users of each input and opens the
//! link while there are any.
//!
//! ## Who owns what
//!
//! The caller maps the registers, keeps the component clocked and powered,
//! reserves the trace ID of an aggregating NoC and orders sinks, links and
//! sources. The trace of all inputs goes through or none of it, for there
//! is no enable bit per input.
//!
//! ## Concurrency contract
//!
//! One owner per NoC. Every operation is synchronous. There is no
//! interrupt and no claim against an external debugger, as in Linux.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new, identify | trace_noc_probe |
//! | run | acquire | trace_noc_enable, interconnect_trace_noc_enable |
//! | drain | flush, flushed | flush_req_store, flush_status_show |
//! | stop | release, stop | trace_noc_disable, interconnect_trace_noc_disable |
//! | recover | recover | none |
//!
//! ## Wiring it into a kernel
//!
//! Enable a path from the sink to the source: call [`Controller::acquire`]
//! with the number of the input port on the way. Disable it from the source
//! to the sink with [`Controller::release`]. After power loss call
//! [`Controller::recover`] before the sources start again.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, IDENTITY, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Layout, Packets, Variant};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-trace-noc";
