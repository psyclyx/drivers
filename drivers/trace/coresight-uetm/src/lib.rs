//! # halos-coresight-uetm
//!
//! Micro-architecture trace monitors (UETM) in the CPUs of the SM8850.
//!
//! ## Layers
//!
//! [`wire`] decodes what the power firmware says about each monitor.
//! [`Program`] is the register image. [`Controller`] writes it and starts
//! and stops the trace through [`Firmware`].
//!
//! ## Who owns what
//!
//! The firmware owns the monitors and tells where their registers are. The
//! caller maps them, provides the vendor protocol of SCMI, keeps the CPU
//! or cluster powered, reserves a trace ID and routes the trace to a sink.
//!
//! ## Concurrency contract
//!
//! One owner per monitor. All of them share the firmware port, so serialize
//! that. There is no interrupt.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | find, new | uetm_scmi_init, uetm_scmi_get_uetm_config |
//! | configure | load | uetm_store_config |
//! | run | start | uetm_scmi_set_uetm_config, uetm_scmi_start_uetm_trace |
//! | stop | stop | uetm_disable |
//! | recover | reset | none |
//!
//! ## Wiring it into a kernel
//!
//! For each node call [`find`], map the window it returns and create a
//! [`Controller`]. To trace, enable the sink and the links, load, admit the
//! trace ID in the control and status registers of the trace router, then
//! start. To end, stop, drain the sink, withdraw the ID and release it.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
mod program;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, Place, State, find};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use program::{Program, State as Trigger};
/// The vendor protocol of the CPU control processor, bound to
/// [`wire::ALGORITHM`].
pub use scmi::Firmware;
pub use wire::{Kind, Unit};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-uetm";
