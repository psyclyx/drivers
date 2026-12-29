//! # halos-nu1669
//!
//! NU1669 wireless power receiver with a direct charging path and a
//! reverse transmitter. The reference is Oplus
//! `v2/wireless_ic/oplus_hal_nu1669.{c,h}` in the SM8850 release.
//!
//! ## Layers
//!
//! [`wire`] names the firmware's shared structure, events, limits and
//! packets. [`Controller`] owns the command buffer and the power paths.
//! [`Image`] checks a firmware file that [`Controller::program`] writes.
//!
//! ## Who owns what
//!
//! The caller lends the I²C bus and the RX enable GPIO as [`Enable`]. It
//! owns the connect and event interrupts, the boost supply, the firmware
//! image, the foreign object coefficients and the charge curve.
//!
//! ## Concurrency contract
//!
//! One owner serializes all calls. After a cancelled call the state is
//! [`State::Changing`] or unchanged. From `Changing`, call
//! [`Controller::shutdown`] and then start again.
//!
//! ## Lifecycle
//!
//! | Stage | API | Vendor |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | nu1669_driver_probe |
//! | program | [`Controller::program`] | nu1669_upgrade_firmware |
//! | start | [`Controller::start`], [`Controller::transmit`] | nu1669_set_rx_enable, nu1669_set_tx_start |
//! | run | [`Controller::service`], [`Controller::supervise`] | nu1669_event_process |
//! | stop | [`Controller::shutdown`] | nu1669_shutdown |
//!
//! ## Wiring it into a kernel
//!
//! Call `start` when the connect GPIO reports a transmitter. Route the
//! event GPIO to `service` and run `supervise` on a timer while power
//! flows. In both, a protection event, limit or bus error cuts power
//! before the call returns. After [`Fault::Unconfirmed`] remove the
//! supply and call [`Controller::power_removed`].
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "nu1669";
mod ctrl;
pub mod error;
mod firmware;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller, Enable, Serviced, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use firmware::{Image, Programmed};
pub use wire::{Events, FodMode, Limits, Message, Mode, Profile, Sample, Trip};
