//! Qualcomm embedded USB device cable mux and charger handoff.
//!
//! ## Layers
//!
//! [`regs`] describes the local cable registers. [`wire`] translates
//! interrupt causes into connector and input-current changes. [`ctrl`]
//! coordinates clock votes, the optional protected mode manager and
//! attachment recovery.
//!
//! ## Who owns what
//!
//! Firmware owns EUD selection. This driver adopts an active route and
//! can return it to the ordinary USB transceiver. It never selects a
//! debug route or services UART data. The host supplies a serialized
//! `scm::Scm` transport, an optional AHB2PHY vote and the USB consumer.
//!
//! ## Concurrency contract
//!
//! Keep one [`Controller`] per block. While running, install one
//! [`IrqHandle`] on the level interrupt. Deliver its samples to
//! [`Controller::on_irq`] in order. Mask the interrupt at the host
//! before deferring attachment recovery. Drain the handler before
//! transferring the mux, suspending or stopping. A previous handle's
//! samples expire when the driver changes ownership.
//!
//! ## Lifecycle
//!
//! | Stage | Operation |
//! |---|---|
//! | attach | [`Controller::new`] validates offsets and time bounds without I/O |
//! | handoff | [`Controller::start`] checks the firmware route and installs cable notification enables |
//! | start | [`Controller::irq_handle`], [`Controller::on_irq`] and [`Controller::service`] |
//! | suspend | [`Controller::suspend`] and [`Controller::resume`] gate only the configuration clock |
//! | stop | [`Controller::release`] relinquishes the transceiver, [`Controller::stop`] removes the listener |
//! | recover | Retry interrupted transitions, or [`Controller::after_isolation`] on physical removal |
//!
//! ## Wiring it into a kernel
//!
//! Supply physical addresses only for firmware-managed words. Map the
//! local controller window separately. On [`Route::Firmware`] hold the
//! QUSB2 rails and publish the standard downstream port indication.
//! Apply [`Change::input`] as a separate input-current vote, leaving
//! charger negotiation and thermal limits in effect. Keep the PHY
//! reserved until [`Controller::release`] succeeds.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;

pub use ctrl::{Config, Controller, Irq, IrqHandle, Route, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use wire::{Cable, Change, Input};

/// Diagnostic device identifier.
pub const DEVICE: &str = "qcom-eud";
