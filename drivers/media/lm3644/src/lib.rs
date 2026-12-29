//! # halos-lm3644
//!
//! Dual flash LED driver for TI LM3644 and LM3644TT on an I²C bus.
//! Register source [TI SNVSA52E sections 8.3–8.6](https://www.ti.com/lit/ds/symlink/lm3644.pdf).
//!
//! ## Layers
//!
//! [`wire`] validates output requests against the detected chip and
//! caller-supplied budgets. [`ctrl`] performs verified setup in standby,
//! changes output mode and retains read-to-clear diagnostic flags.
//!
//! ## Who owns what
//!
//! [`Controller`] owns the output mode and static settings. The caller
//! lends the I²C bus, controls any external triggers and supplies limits
//! for both outputs and their sum. No target MMIO, IRQ or DMA.
//!
//! ## Concurrency contract
//!
//! Serialize all operations. Keep external triggers inactive through
//! configuration. Cancellation can leave a trigger armed or a torch
//! on. Call [`Controller::off`] to disarm or [`Controller::cut_power`]
//! to drive HWEN low without relying on bus access.
//!
//! ## Lifecycle
//!
//! | Stage | API | Device operation |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | validate configuration |
//! | start | [`Controller::start`], [`Controller::power_on`] | identify, standby, static settings |
//! | run | [`Controller::apply`], [`Controller::wait_flash`] | torch, strobe, timeout |
//! | inspect | [`Controller::status`] | flags, last flash, enable |
//! | stop | [`Controller::stop`], [`Controller::cut_power`] | standby or HWEN reset |
//!
//! ## Wiring it into a kernel
//!
//! Apply power and wait for the platform's HWEN settling interval.
//! Validate flash duration, thermal limits and currents against the
//! actual LED assembly. Program the external trigger source after arming.
//! The software flash path has an independent caller-supplied watchdog.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "lm3644";

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;

pub use ctrl::{Config, Controller, Report, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use wire::{
    Budget, Flags, Input, Limits, Monitor, Plan, Ramp, Request, Settings, Strobe, TempPin, Variant,
};
