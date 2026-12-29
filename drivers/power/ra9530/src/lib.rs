//! # halos-ra9530
//!
//! Renesas RA9530 wireless power receiver and reverse transmitter.
//!
//! ## Layers
//!
//! [`regs`] describes the 16-bit register index space. [`wire`] handles
//! Qi packet framing, power units and interrupt bits. [`ctrl`] sequences
//! receive, negotiation and transmit operations. [`channel`] handles
//! bidirectional data, authentication payloads and proprietary packets.
//! [`alignment`] measures coil placement on approved transmitters.
//!
//! ## Who owns what
//!
//! The caller supplies power, the enable line, coil-specific FOD and
//! tuning data, allowed input and output limits, the DC path and the
//! charging policy. Keep the DC load isolated while changing profiles,
//! during recovery and if the device disappears.
//!
//! ## Concurrency contract
//!
//! Serialize client access. In the hard IRQ, wake a worker. Use
//! [`Controller::pending`], drain pending packets, then [`Controller::ack`]
//! only the handled bits. Negotiation consumes only its own events.
//! After cancellation stop and restart before continuing.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux p9221_charger.c, p9221_chip.c |
//! | --- | --- | --- |
//! | attach | `new` | probe |
//! | handoff | `start` | chip_init_params |
//! | reset | external power cycle | receiver enable |
//! | configure | `receive` | write_fod, set_ovp |
//! | start | `start`, `transmit` | enable_interrupts, ra9530_chip_tx_mode |
//! | run | `sample`, `negotiate`, `send` | chip_get_*, renegotiate_pwr, send_data |
//! | stop | `stop` | tx_mode(false), mask interrupts |
//! | recover | `start` | detect and rearm |
//!
//! ## Wiring it into a kernel
//!
//! Pass a live raw I²C adapter on each call. Check mode and calibration
//! before drawing current. Coordinate any change to direct charge with
//! the battery manager. To turn off received power explicitly, send
//! end-of-power before cutting power. Handle thermal, current and voltage
//! interrupts immediately and keep an external disconnect available.
//! Bind [`supply::Supply`] only after calibration and negotiation.
//! [`Controller::firmware`] reads both live image descriptors.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "ra9530";
pub mod alignment;
pub mod channel;
pub mod ctrl;
pub mod error;
pub mod firmware;
pub mod outputs;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod supply;
pub mod wire;
pub use ctrl::{Config, Controller, Receiver, Retries, State, Timeouts, Transmitter};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Capabilities, Capacitors, Detected, Events, Mode, Reason, Sample};
