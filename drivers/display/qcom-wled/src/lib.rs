//! # halos-qcom-wled
//!
//! Qualcomm WLED5 in PM6150L and PM8150L. Two SPMI peripherals,
//! one boost converter, four sink strings and two brightness modulators.
//!
//! ## Layers
//!
//! [`wire`] encodes limits and flash budgets. [`ctrl`] owns reset,
//! brightness and sink calibration. [`flash`] drives the timed flash path.
//!
//! ## Who owns what
//!
//! Supply the SPMI page identities and electrical limits. The caller
//! owns the panel, supply and thermal budget, and serializes operations
//! with external flash triggers and any other PMIC writers.
//!
//! ## Concurrency contract
//!
//! Mask and acknowledge the PMIC lines in the arbiter, then call
//! `on_irq` from a worker. After cancellation issue `stop` and
//! reinitialize before reuse. Keep the bus powered through shutdown.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | wled_configure |
//! | handoff | `handoff` | wled_get_brightness |
//! | configure | `start` | wled5_setup |
//! | run | `brightness` | wled_update_status |
//! | recover | `on_irq`, `calibrate` | wled_auto_calibrate |
//! | stop | `stop` | wled_module_enable(0) |
//!
//! ## Wiring it into a kernel
//!
//! Bind the two SPMI windows to their control and sink peripherals. Route
//! the fault interrupts to a worker that can access the PMIC. Coordinate
//! brightness changes with the panel's enable and blank sequence.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic source.
pub const DEVICE: &str = "qcom-wled";
pub mod ctrl;
pub mod error;
pub mod flash;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Battery, Config, Flash, Light, Modulator, Profile, Source, Status, Width};
