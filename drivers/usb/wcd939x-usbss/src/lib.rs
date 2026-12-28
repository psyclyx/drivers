//! WCD939x USB-C analog switch over I²C.
//!
//! The switch sits between the connector and everything that shares its
//! pins: D+/D- go to the USB PHY, to the fast charger or to the codec's
//! headphone outputs, and SBU1/SBU2 go to DisplayPort AUX or to the
//! headset's microphone and ground.
//!
//! ## Layers
//!
//! [`regs`] names the registers this driver owns and their fields.
//! [`wire`] holds the cable, mode and threshold types and the ordered
//! register programs. [`ctrl`] keeps the register shadow and runs them.
//!
//! ## Who owns what
//!
//! The caller owns the `vdd-usb-cp` supply, the optional reset pins, the
//! I²C adapter, the shared-memory cell that requests a [`Mode`] and its
//! interrupt, the Type-C policy and the codec. [`Controller`] owns every
//! register in [`regs::Reg`].
//!
//! ## Concurrency contract
//!
//! One owner; every operation takes `&mut self`. There is no DMA and no
//! interrupt handler here. A dropped operation leaves the state
//! [`State::Configuring`]: call [`Controller::start`] again.
//!
//! ## Lifecycle
//!
//! | Stage | Operation |
//! |---|---|
//! | attach | [`Controller::new`] checks the address without I/O |
//! | handoff, reset, configure | [`Controller::start`] leaves standby and restores USB routing |
//! | run | [`Controller::attach`], [`Controller::detach`], [`Controller::request`] |
//! | recover | [`Controller::check`] finds a surge reset, [`Controller::recover`] replays the registers |
//! | stop | [`Controller::stop`] returns the pins to USB |
//!
//! ## Wiring it into a kernel
//!
//! Turn the supply on and call `start`. Read the mode cell, decode it with
//! [`Mode::from_cell`] and pass it to `request`; repeat on each cell
//! interrupt, after resuming the adapter and after a headset is detached.
//! Forward cable events. While a cable is attached call `check`
//! periodically (the vendor uses 15 s) and `recover` when it says so.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;

pub use ctrl::{Config, Controller, Recovered, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use wire::{Cable, Mode, Orientation, Power, Threshold};

/// Device name in diagnostics.
pub const DEVICE: &str = "wcd939x-usbss";
