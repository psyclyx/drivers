//! I²C control of a single-port eUSB2 to USB 2.0 repeater.
//!
//! ## Layers
//!
//! [`regs`] names the byte addresses. [`wire`] validates the tune fields.
//! [`ctrl`] sequences the supply handoff, readiness time and I²C requests.
//!
//! ## Who owns what
//!
//! The caller controls VDD33 and pin selection and owns the I²C bus.
//! [`Controller`] keeps the slave address, a borrowed tuning program and
//! the time when the repeater can accept its first RAP or I²C request.
//!
//! ## Concurrency contract
//!
//! Serialize supply notifications, USB role changes, system sleep and all
//! I²C accesses. Keep the rail stable over each operation. There is no DMA
//! or direct interrupt handler. The adapter owns request completion.
//!
//! ## Lifecycle
//!
//! | Stage | Operation |
//! |---|---|
//! | attach | [`Controller::new`] validates the complete program |
//! | handoff | [`Controller::supply`] records the rail change and current data request |
//! | reset | a new supply-on notification restarts the readiness timer |
//! | configure | [`Controller::start`] selects active mode, applies and checks tuning |
//! | start / stop | [`Controller::suspend`], [`Controller::resume`] and [`Controller::stop`] |
//! | recover | after a failed change ensure disabled mode with [`Controller::stop`], then restart |
//!
//! ## Wiring it into a kernel
//!
//! Select the initial pins and call [`Controller::supply`] immediately
//! after power becomes valid. Start the repeater before bringing up the
//! eUSB2 link. Stop the link before requesting Disabled mode. Forward
//! changes in rail state even while I²C access is suspended.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;

pub use ctrl::{Config, Controller, Monitor, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use wire::Tune;

/// Device name in diagnostics.
pub const DEVICE: &str = "eusb-repeater";
