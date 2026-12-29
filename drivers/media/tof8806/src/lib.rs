//! # halos-tof8806
//!
//! The ams OSRAM TOF8806 (TMF8806) single-zone laser ranging sensor on
//! an I²C bus, running the measurement application in its ROM.
//!
//! ## Layers
//!
//! [`wire`] encodes the measurement command, the calibration and state
//! records, and decodes result pages. [`ctrl`] wakes the chip, starts
//! the application, measures, calibrates and stops.
//!
//! ## Who owns what
//!
//! [`Controller`] owns the chip's power state, its algorithm state and
//! the clock correction. The caller lends the I²C bus and the enable
//! line for each call. There is no MMIO, no DMA and no interrupt handler:
//! an interrupt line, where one is routed, only tells the caller when to
//! call [`Controller::service`].
//!
//! ## Concurrency contract
//!
//! One owner serializes every call. A dropped future leaves the chip in
//! an unknown phase: call [`Controller::stop`] or [`Controller::start`],
//! both stop a measurement that may be running.
//!
//! ## Lifecycle
//!
//! | Stage | API | Device operation |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | validate configuration |
//! | start | [`Controller::power_on`], [`Controller::start`] | wake, identify, start the ROM application |
//! | calibrate | [`Controller::calibrate`] | measure the module's optical crosstalk |
//! | run | [`Controller::measure`], [`Controller::service`], [`Controller::wait_frame`] | periodic or single results |
//! | stop | [`Controller::stop`], [`Controller::cut_power`] | stop, standby, enable line low |
//!
//! ## Wiring it into a kernel
//!
//! Switch the supply on, then call `power_on`. On a board without an
//! interrupt line, call `service` once per measurement period.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "tof8806";

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;

pub use ctrl::{Config, Controller, Info, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use wire::{Algorithm, Calibration, ClockRatio, Frame, Measure, Spads, StateData, Thresholds};
