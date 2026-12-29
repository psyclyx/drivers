//! # halos-rt6160
//!
//! Richtek RT6160 buck-boost converter with an enable input and two
//! independently programmable voltage selectors.
//!
//! ## Layers
//!
//! [`wire`] maps the register fields, operating modes, voltage codes
//! and fault indications. [`ctrl`] owns the I²C transactions, verified
//! settings, power transitions and settling delays.
//!
//! ## Who owns what
//!
//! The controller keeps the last committed settings across a power
//! cycle. The caller lends the adapter and any GPIO lines. It chooses
//! the active VSEL level and voltage limits for the attached load.
//!
//! ## Concurrency contract
//!
//! Use one owner for the chip. Exclude competing register accesses and
//! VSEL changes throughout a transition. After cancellation during a
//! write or power-up, call [`Controller::start`] with EN asserted to
//! converge to the last committed settings. Quiesce the adapter first
//! and use the same monotonic clock across retries. A failed start can leave
//! EN asserted. Explicitly disable when power must be removed.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | rt6160_probe |
//! | start | [`Controller::start`], [`Controller::enable`] | probe, rt6160_enable |
//! | run | [`Controller::apply`], [`Controller::status`] | regulator ops |
//! | stop | [`Controller::stop`], [`Controller::disable`] | rt6160_disable |
//!
//! ## Wiring it into a kernel
//!
//! Configure GPIO direction and supply the I²C address. Call `enable`
//! with a logical GPIO line, or `start` if EN is managed externally.
//! The caller owns the load and the VSEL pin. Use `select` with a
//! physical pin number to change the active bank after programming.
//! No IRQ, host MMIO or DMA engine is needed.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "rt6160";

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;

pub use ctrl::{Config, Controller, Detected, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use regulator::Faults;
pub use wire::{Bank, Mode, Ramp, Settings, Status, Voltage};
