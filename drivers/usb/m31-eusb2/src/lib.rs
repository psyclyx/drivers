//! M31 eUSB2 PHY in Qualcomm's wrapper, as in the SM8850.
//!
//! ## Layers
//!
//! [`regs`] maps the wrapper's control block. [`wire`] holds the vendor's
//! three register sequences, the reference rates and the check on board
//! writes. [`ctrl`] orders power, the repeater, clocks, reset and suspend.
//!
//! ## Who owns what
//!
//! The PHY owner keeps a [`Controller`] and the borrowed board writes. One
//! asynchronous callback owns the regulators, clocks, reset line, eUSB2
//! repeater, EUD detect word and the EUD enable word behind the secure
//! monitor. The caller samples the EUD enable word and passes it in.
//!
//! ## Concurrency contract
//!
//! Serialize all calls, including the hand-over to the embedded USB
//! debugger (EUD). The PHY raises no interrupt of its own. Line wake
//! interrupts belong to the USB controller's glue.
//!
//! ## Lifecycle
//!
//! | Stage | Operation |
//! |---|---|
//! | attach | [`Controller::new`] checks board writes without I/O |
//! | handoff | [`Controller::start`] with a live debugger powers the PHY and leaves its registers alone |
//! | reset / configure | [`Controller::start`] resets and programs the PHY |
//! | start / stop | [`Controller::suspend`], [`Controller::resume`], [`Controller::disconnect`], [`Controller::stop`] |
//! | recover | retry [`Controller::stop`] until it releases every vote, then start |
//!
//! ## Wiring it into a kernel
//!
//! Map the PHY window and translate [`Resource`] into platform calls. Read
//! the reference clock's rate and convert it with [`Reference::from_hz`].
//! Start before the USB controller leaves reset, suspend after its bus has
//! suspended, and disconnect once the cable is gone.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;

pub use ctrl::{Config, Controller, Resource, Role, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Reference, Step, Write};

/// Device name in diagnostic events.
pub const DEVICE: &str = "m31-eusb2";
