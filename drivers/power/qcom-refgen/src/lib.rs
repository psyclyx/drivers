//! # halos-qcom-refgen
//!
//! Qualcomm reference generator and bias regulator.
//!
//! ## Layers
//!
//! [`Config`] selects the split bias and bandgap controls or Kona's
//! single power-down bit. [`Controller`] also implements [`regulator::Level`]
//! for a resolved binary vote.
//!
//! ## Who owns what
//!
//! The caller maps the register window and combines consumers' requests.
//! One controller owns the enable fields. Preserve other fields, including
//! BANDGAP_BYPASS when a PHY shares the control word.
//!
//! ## Concurrency contract
//!
//! Serialize the register window with other read-modify-write users.
//! There are no IRQs or waits. A write is followed by a readback before
//! advancing to the next step. Retry the requested setting after a failed
//! write or call `stop` to restore the boot fields.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | refgen_probe |
//! | handoff | `start` | refgen_is_enabled, refgen_kona_is_enabled |
//! | configure | `set_enabled` | refgen_enable, refgen_disable, refgen_kona_enable, refgen_kona_disable |
//! | stop | `stop` | return original fields to firmware |
//! | recover | `set_enabled` | reapply an interrupted sequence |
//!
//! ## Wiring it into a kernel
//!
//! Use a level of one for the enabled state and zero to disable.
//! The platform controls clocks and runtime power around these operations.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use ctrl::{Config, Controller, Snapshot, State};
pub use error::{Error, Fault, Invalid, Result};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-refgen";
