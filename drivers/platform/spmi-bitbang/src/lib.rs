//! GPIO-driven SPMI active master.
//!
//! ## Layers
//!
//! [`wire`] validates and encodes register commands. [`ctrl`] drives
//! the clock, changes data direction and checks responses. [`Port`]
//! provides [`spmi::Spmi`] extended long transfers.
//!
//! ## Who owns what
//!
//! The host selects the two pads, configures their electrical properties
//! and ensures exclusive bus ownership. The controller owns timing,
//! framing, direction changes, turnaround, parity and acknowledgement.
//!
//! ## Concurrency contract
//!
//! One transaction runs at a time. Keep both pads reserved during the
//! entire command. A cancelled future may leave a driven or incomplete
//! bus. Call [`Controller::recover`] before reusing it. The interrupted
//! target may have applied a write. Check it before resubmission.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | spmi_bb_probe |
//! | release pins | [`Controller::start`] | gpiod_get, GPIOD_IN |
//! | access | [`Port::transaction`], [`spmi::Spmi::transfer`] | spmi_bb_read_cmd, spmi_bb_write_cmd |
//! | recover | [`Controller::recover`] | spmi_disable |
//! | stop | [`Controller::stop`] | spmi_bb_remove |
//!
//! ## Wiring it into a kernel
//!
//! Configure both pads as GPIO inputs with the required bias and drive.
//! Provide a monotonic clock and a timer fast enough to meet the bus
//! timing. Use [`Controller::port`] to lend both lines to one SPMI user.
//! This adapter has no IRQ or DMA resources.
//!
//! linux: `drivers/spmi/spmi_bit_bang.c` in the GS modules.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "spmi-bitbang";
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller, Port, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result};
pub use wire::Address;
