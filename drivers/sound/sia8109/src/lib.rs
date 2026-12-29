//! # halos-sia8109
//!
//! SI-IN SIA8109 analogue amplifier with OWI mode selection and I²C control.
//!
//! ## Layers
//!
//! [`wire`] encodes one-wire pulse trains and scene tables. [`ctrl`] drives
//! the logical GPIO lines and verifies the I²C image before use.
//!
//! ## Who owns what
//!
//! The caller supplies the I²C address, GPIO lines, audio route and power
//! rails. [`Controller`] holds one amplifier’s state. Pass shared supplies,
//! clocks and routing through the platform separately.
//!
//! ## Concurrency contract
//!
//! Serialize control operations. Use a clock with microsecond precision
//! for OWI or provide the pulse train externally and use `configure`.
//! The analogue path carries the signal independently of I²C. There is no
//! interrupt or DMA interface.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | sia81xx_dev_init |
//! | reset | `power_up` | __sia81xx_owi_write_mode |
//! | handoff | `configure` | sia8109_check_chip_id |
//! | configure | `configure` | sia81xx_reg_init |
//! | start | `start` | sia81xx_resume |
//! | run | `boost`, `set_boost`, `verify` | sia81xx_volme_boost_get/set |
//! | stop | `stop` | sia81xx_suspend |
//! | recover | `stop` then `start` | sia81xx_reboot |
//!
//! ## Wiring it into a kernel
//!
//! Keep the signal muted through startup and any scene or mode change.
//! Call `start` for the combined GPIO and I²C path, or `power_up` then
//! `configure` to acquire the bus only after settling. On cancellation,
//! call `stop` before retrying. With external power control, assert reset
//! externally then call `detach`.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "sia8109";
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller, Pins, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Boost, Mode, Profile, Scene};
