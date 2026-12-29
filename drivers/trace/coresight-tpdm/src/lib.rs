//! # halos-coresight-tpdm
//!
//! CoreSight Trace, Profiling and Diagnostics Monitor.
//!
//! ## Layers
//!
//! [`wire`] decodes the implemented data sets and register fields.
//! [`Program`] borrows the requested configuration. [`Controller`]
//! owns one monitor, including its counter selectors and signal samplers.
//! [`regs`] defines the register layout.
//!
//! ## Who owns what
//!
//! The host supplies the clock and regulator sequence, AMBA binding,
//! monitor-specific signal descriptions and an authorized mapping.
//! The downstream aggregator supplies the shared ATB ID. No per-monitor
//! software identifier is written into the trace stream.
//!
//! ## Concurrency contract
//!
//! Serialize every control operation, counter selector and overflow
//! read on a given instance. This monitor has no dedicated CPU interrupt
//! in the reference integration. The host handles external event routing.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new, identify | tpdm_probe, tpdm_parse_of_data |
//! | configure | start | __tpdm_enable |
//! | run | counter, capture, shadow, overflow, sample, mark | bc_counter_sel_store, tc_capture_mode_store, cmb_read_ctl_reg_store |
//! | stop | stop | __tpdm_disable |
//! | recover | stop, start | tpdm_disable, tpdm_enable |
//!
//! ## Wiring it into a kernel
//!
//! Start downstream aggregation and trace links first. Provide only
//! the supported data sets and a complete register image for each one.
//! The driver checks the image before issuing programming writes. For a
//! power transition stop the monitor first and retain the desired program
//! in the host. Start again after restoring clocks and the output path.
#![no_std]
#![forbid(unsafe_code)]
mod counters;
mod ctrl;
pub mod error;
mod program;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use program::{
    Basic, Continuous, Counters, Discrete, General, Lanes, Program, Tenure, Trigger,
};
pub use wire::{
    Bank, Caps, Datasets, Integration, Msrs, Options, Overflow, Part, Selector, Support,
};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-tpdm";
