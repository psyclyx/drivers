//! # halos-ir-spi
//!
//! Consumer infrared transmitter: an LED driver on an SPI data output. The
//! message is the light itself, one bit per clock, carrier included.
//! linux: oplus_consumer_ir/oplus_ir_spi.c and oplus_ir_core.c.
//!
//! ## Layers
//!
//! [`Modulator`] turns mark and space times into a bit image. [`Blaster`]
//! sends a finished [`Burst`] and tracks whether the LED may be left lit.
//!
//! ## Who owns what
//!
//! The caller owns the pattern, the image buffer and the SPI adapter, and
//! switches the LED supply where a board has one.
//!
//! ## Concurrency contract
//!
//! One burst at a time. A burst is one SPI message, since a gap between
//! messages would distort the timing.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Blaster::new`] | oplus_ir_spi_probe |
//! | configure | [`Modulator::new`] | parse_hw_spi_config |
//! | run | [`Modulator::encode`], [`Blaster::send`] | ir_spi_file_write |
//! | recover | [`Blaster::quiet`] | none |
//!
//! ## Wiring it into a kernel
//!
//! Pass the SPI clock the adapter really produces to [`Modulator::new`].
//! Allocate [`Modulator::size`] bytes, encode, then send. After an error or
//! a dropped send, recover the adapter and call [`Blaster::quiet`].
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "ir-spi";
mod ctrl;
pub mod error;
mod modulate;
#[cfg(kani)]
mod proofs;
pub use ctrl::{Blaster, State};
pub use error::{Error, Fault, Invalid, Result};
pub use modulate::{
    Burst, CARRIER_MAX, CARRIER_MIN, CLOCK_MAX, CLOCK_MIN, DUTY, MAX_PATTERN, MAX_SIZE, Modulator,
};
