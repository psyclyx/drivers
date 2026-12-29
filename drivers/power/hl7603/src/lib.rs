//! # halos-hl7603
//!
//! HL7603 and HL7603A bypass boost converter. It passes the battery
//! voltage through and boosts when the battery falls below the target.
//! The reference is Oplus `v2/charger_ic/oplus_hal_hl7603.c` in the
//! SM8850 release.
//!
//! ## Layers
//!
//! [`wire`] has the register codes and status. [`Controller`] applies the
//! factory correction, installs verified settings and reports status.
//!
//! ## Who owns what
//!
//! The caller lends the I²C bus and chooses the output voltage, its
//! ceiling and the current limit for the attached load. The ID strap that
//! tells which board variant is fitted is read by the caller.
//!
//! ## Concurrency contract
//!
//! One owner serializes all calls. After a cancelled call the state is
//! [`State::Configuring`] or unchanged. [`Controller::start`] recovers it
//! and also closes a test mode that was left open.
//!
//! ## Lifecycle
//!
//! | Stage | API | Vendor |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | hl7603_driver_probe |
//! | start | [`Controller::start`] | hl7603_hardware_init |
//! | run | [`Controller::set_output`], [`Controller::status`] | oplus_set_byb_vout, oplus_get_byb_status |
//! | stop | [`Controller::stop`] | hl7603_driver_remove |
//!
//! ## Wiring it into a kernel
//!
//! Call `start` once the bus is up, and again after the chip lost power.
//! Poll `status` for faults. No interrupt or DMA is involved.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "hl7603";
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{CurrentLimit, Output, Path, Switching, Variant};
