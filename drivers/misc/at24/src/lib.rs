//! # halos-at24
//!
//! Banked AT24 serial EEPROM over [`i2c::I2c`], including 24C08.
//!
//! ## Layers
//!
//! [`wire`] describes bank selection, word-address prefixes and page
//! boundaries. [`ctrl`] performs I²C transactions, bounded acknowledge
//! polling and page verification.
//!
//! ## Who owns what
//!
//! [`Controller`] owns the geometry and the number of bytes confirmed
//! in the current request. The caller supplies an adapter for each
//! operation and reserves every address used by the part.
//!
//! ## Concurrency contract
//!
//! Use one owner per physical EEPROM. The caller controls the supply,
//! write-protect pin and access shared with other bus masters. Keep the
//! supply present through completion of a write or recovery. If a write
//! is cancelled the page in [`State::Uncertain`] must be rechecked.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | at24_probe |
//! | start | [`Controller::start`] | one-byte test read |
//! | run | [`Controller::read`], [`Controller::write`] | at24_read, at24_write |
//! | recover | [`Controller::start`] | at24_regmap_read acknowledgement polling |
//! | stop | [`Controller::stop`] | at24_remove |
//!
//! ## Wiring it into a kernel
//!
//! Select the chip and bank-zero target address. Configure the actual
//! write page size and choose read-only access for calibration storage
//! as appropriate. Start after power-up and stop before removing power.
//! This is an I²C target with no host registers, DMA engine or IRQ.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "at24";

mod cells;
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;

pub use ctrl::{Config, Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use wire::{Chip, Chunk, Geometry};
