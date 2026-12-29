//! # halos-bq25600
//!
//! BQ25600, BQ25600D and BQ25601D in parallel charger mode.
//!
//! ## Layers
//!
//! [`wire`] handles the charger fields, [`ctrl`] serializes the parallel
//! charging path and [`error`] translates adapter faults. [`parallel`]
//! binds the charge enable pin to a primary charger budget.
//!
//! ## Who owns what
//!
//! The platform supplies the I²C client address, charge profile and CE
//! GPIO, observes battery limits and coordinates with the primary charger.
//! Keep the external charge enable inactive during programming and on
//! cancellation, bus loss or a watchdog expiry.
//!
//! ## Concurrency contract
//!
//! Hold exclusive ownership of the part. Run [`Controller::status`] from
//! a worker after the hard IRQ. Reading REG09 consumes fault history.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `with_variant` | parallel_charger_probe |
//! | handoff | `start` | identify and disable |
//! | configure | `start` | init_device, set_charge_profile |
//! | start | `enable` | parallel_set_chg_suspend(false) |
//! | run | `status`, `kick` | update_status, reset_watchdog_timer |
//! | stop | `stop` | parallel_set_chg_suspend(true) |
//! | recover | `start` | reapply full profile |
//!
//! ## Wiring it into a kernel
//!
//! Pass an adapter and a sleep/diagnostics handle to each operation.
//! For BQ25601D, select [`Variant::Bq25601D`] explicitly. REG0B alone
//! cannot distinguish its voltage table from that of BQ25601.
//! Start with CE inactive, negotiate limits, program a profile, enable
//! and then assert CE. Deassert CE before stopping. Reconfigure to change
//! limits. Schedule watchdog service when the selected mode requires it.
//! For coordinated operation lend [`parallel::Parallel`] to the primary
//! with a verified [`charger::secondary::Grant`]. It controls CE and
//! services the watchdog on every successful check.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "bq25600";
pub mod ctrl;
pub mod error;
pub mod parallel;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Detected, Faults, Ovp, Phase, Profile, Status, Variant, Watchdog};
