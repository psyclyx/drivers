//! # halos-ucsi
//!
//! Operating system policy manager for the USB Type-C Connector System
//! Software Interface. Linux `drivers/usb/typec/ucsi/{ucsi.c,ucsi.h}`.
//!
//! ## Layers
//!
//! [`wire`] encodes commands and decodes the connector change
//! indication, capabilities, status and power objects. [`Opm`] orders
//! reset, notification setup, commands and acknowledgements. A platform
//! transport implements [`Mailbox`].
//!
//! ## Who owns what
//!
//! The platform owns the mailbox memory and its transport. [`Opm`]
//! keeps the version, capability and a set of changed connectors. The
//! kernel's Type-C class decides when to swap roles, enter alternate
//! modes or draw current. The firmware behind the mailbox runs USB PD.
//!
//! ## Concurrency contract
//!
//! One owner serializes commands. Call [`Opm::poll`] after a transport
//! notification, or on a slow timer if notifications can be lost. A
//! cancelled command leaves the firmware state unknown, and every later
//! call returns [`Invalid::State`] until [`Opm::start`] runs again.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Opm::new`] | ucsi_create |
//! | start | [`Opm::start`] | ucsi_init |
//! | run | [`Opm::poll`], [`Opm::change`] | ucsi_handle_connector_change |
//! | stop | [`Opm::stop`] | ucsi_unregister |
//! | recover | [`Opm::lost`], [`Opm::start`] | ucsi_reset_ppm |
//!
//! ## Wiring it into a kernel
//!
//! Bind a mailbox, call `start`, then read the status of each connector
//! once. After that service the connectors returned by `poll` with
//! `change`, which acknowledges the change. Report `lost` when the
//! firmware restarts.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "ucsi";
pub mod error;
mod opm;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use opm::{Mailbox, Opm, State, Timeouts};
pub use wire::{
    AltMode, Capability, Cci, Command, ConnectorCapability, ConnectorStatus, DataRole, ErrorStatus,
    PowerRole, Recipient, Version,
};
