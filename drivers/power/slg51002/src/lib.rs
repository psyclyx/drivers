//! # halos-slg51002
//!
//! SLG51002 camera PMIC over I²C. One serialized owner serves all eight
//! LDO channels, GPIOs, power-sequence controls and interrupt sources.
//!
//! ## Layers
//!
//! [`regs`] and [`wire`] describe the register layout, voltage ranges,
//! pin routing, sequencing slots and event bits. [`ctrl`] implements
//! identification, protected register updates and rail control. [`power`]
//! handles external supply lines. [`pins`] and [`irq`] share the owner.
//!
//! ## Who owns what
//!
//! [`Controller`] keeps the detected identity, fuse limits and pending
//! events. The caller supplies an I²C adapter and owns the external
//! power lines and every attached consumer. Initialization overrides
//! are borrowed for the duration of start.
//!
//! ## Concurrency contract
//!
//! Serialize all access, including the threaded IRQ worker. A hard IRQ
//! handler should mask the external IRQ and schedule [`Controller::take_irq`].
//! Re-enable delivery after draining. Restart a cancelled or failed update
//! to ensure privileged configuration access has been closed. No caller
//! should use the target through a second bus handle while it is active.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | slg51002_i2c_probe |
//! | start | [`Controller::start`], [`Controller::power_on`] | slg51002_config_tuning |
//! | run | [`Controller::set_voltage`], [`Controller::set_enabled`] | regulator ops |
//! | run | [`Controller::configure_pin`], [`Controller::set_pin`] | pinctrl ops |
//! | worker | [`Controller::take_irq`] | slg51002_work_func |
//! | stop | [`Controller::stop`], [`Controller::power_off`] | slg51002_power_off |
//!
//! ## Wiring it into a kernel
//!
//! Choose a [`Mode`] matching the installed device configuration.
//! Configure the pads and use [`PowerLines`] or sequence power externally.
//! Keep controls stable through the driver's idle checks. Pass any
//! routing and timing choices as validated [`Patch`] slices on every
//! power-up. No IRQ handler sleeps and no target MMIO or DMA is required.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "slg51002";

mod access;
pub mod ctrl;
mod demand;
pub use demand::Outputs;
pub mod error;
pub mod irq;
pub mod pins;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;

pub use ctrl::{Config, Controller, Detected, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use pins::{Direction, PinState};
pub use power::PowerLines;
pub use regulator::{Faults, LinearRange, Selection, Status};
pub use wire::{Events, FaultLog, IrqMask, Mode, Patch, Rail, Revision, Slot};
