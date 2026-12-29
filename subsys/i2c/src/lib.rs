//! # halos-i2c
//!
//! The I2C/SMBus core every adapter and client driver in this workspace
//! shares: the vocabulary of Linux `include/linux/i2c.h` and
//! `include/uapi/linux/i2c.h` (messages, flags, functionality bits, SMBus
//! protocols and data), the adapter traits (`struct i2c_algorithm`), the
//! client helpers (`i2c_smbus_read_byte_data` and friends), SMBus PEC, and
//! the SMBus-over-I2C emulation of `drivers/i2c/i2c-core-smbus.c`. No
//! adapter registry, no device model, no bus locking: the caller owns the
//! adapter value and hands it to a client by `&mut`.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`addr`] | [`Addr`]: 7- or 10-bit, Linux's validity rules, the wire address byte |
//! | [`batch`] | optional [`batch::Sequencer`] for a hardware-triggered list of writes |
//! | [`msg`] | [`Msg`]/[`Buf`] (`struct i2c_msg`), [`MsgFlags`] (`I2C_M_*`), [`Func`] (`I2C_FUNC_*`) |
//! | [`smbus`] | [`Xfer`], [`Protocol`], [`ReadWrite`], [`Data`] (`union i2c_smbus_data`), the argument check, CRC-8 PEC |
//! | [`bus`] | the traits [`Adapter`], [`I2c`] (`master_xfer`), [`Smbus`] (`smbus_xfer`); [`Client`] with SMBus and raw register accessors |
//! | [`emulate`] | `i2c_smbus_xfer_emulated` as two pure functions and [`Emulated`], which makes any `I2c` an `Smbus` |
//! | [`error`] | [`ErrorKind`] (one per Linux fault code), [`BusError`], which every adapter error implements, and [`FaultKind`], which makes an adapter's `hw::Error` one |
//!
//! ## Who owns what
//!
//! An adapter crate (`halos-i2c-i801`, `halos-i2c-designware`) owns its
//! registers and implements [`Adapter`] plus [`I2c`] and/or [`Smbus`]. A
//! client crate (`halos-i2c-hid`) is generic over the trait it needs and
//! holds only plain data (a [`Client`]: address and PEC flag); the adapter
//! is passed to each call as `&mut B`, so one adapter serves many clients
//! in whatever arrangement the caller chooses.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability here. An I2C bus runs
//! one transfer at a time and every transfer method takes `&mut self`, so
//! the bus lock Linux takes in `i2c_transfer` is the caller's `&mut`.
//!
//! ## Waiting
//!
//! [`I2c::transfer`] and [`Smbus::smbus_xfer`] are `async` and generic over
//! the caller's `H: Sleep + Diag`: the adapter polls its hardware and
//! sleeps between polls through `Sleep::sleep`, under bounds in its own
//! `Timeouts`. Everything else in this crate is synchronous and pure.
//!
//! ## Lifecycle
//!
//! The core has no device; the stages belong to the adapters. A client's
//! lifecycle is its own crate's (`halos-i2c-hid`'s table).
//!
//! | Stage | Here |
//! |-------|------|
//! | attach | an adapter's `Controller::new`; a client is a [`Client::new`] value |
//! | handoff / reset / configure | the adapter's |
//! | start | the first [`I2c::transfer`] / [`Smbus::smbus_xfer`] |
//! | stop | drop the client; the adapter's own `stop` |
//! | recover | the adapter's (i801 kill, DesignWare bus recovery); [`ErrorKind::is_retryable`] says when Linux retries |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! adapter:  let mut smbus = i2c_i801::Controller::new(regs, pci, cfg)?;   // implements Smbus
//!           let mut i2c   = i2c_designware::Controller::new(regs, cfg)?; // implements I2c
//! client:   let spd = Client::new(Addr::new(0x50));
//!           let b = spd.read_byte_data(&mut smbus, hal, 2).await?;           // native SMBus
//!           let mut emu = Emulated(&mut i2c);
//!           let w = spd.read_word_data(&mut emu, hal, 0).await?;              // SMBus over I2C
//!           spd.write_read(&mut i2c, hal, &[0], &mut buf).await?;             // raw I2C
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "i2c";

#[cfg(test)]
extern crate std;

pub mod addr;
pub mod batch;
pub mod bus;
pub mod emulate;
pub mod error;
pub mod msg;
mod reg;
pub mod smbus;

#[cfg(kani)]
mod proofs;

pub use addr::Addr;
pub use bus::{Adapter, Client, I2c, Smbus, SmbusError};
pub use emulate::Emulated;
pub use error::{BusError, ErrorKind, FaultKind};
pub use msg::{Buf, Func, Msg, MsgFlags};
pub use smbus::{Data, I2C_SMBUS_BLOCK_MAX, Protocol, ReadWrite, Xfer};
