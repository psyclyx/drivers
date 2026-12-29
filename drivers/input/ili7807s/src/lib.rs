//! # halos-ili7807s
//!
//! Ilitek ILI7807S, SPI touchscreen with downloadable P5.x firmware.
//!
//! ## Layers
//!
//! [`firmware`] validates a binary ILI container. `ice` performs IRAM
//! programming through the controller's ICE port. [`wire`] decodes P5.x
//! packets and [`ctrl`] owns mode and interrupt service.
//!
//! ## Who owns what
//!
//! The caller supplies trusted panel firmware and provides SPI for each
//! operation. GPIO reset, DSI synchronization and power belong to the board.
//!
//! ## Concurrency contract
//!
//! Mask the interrupt during firmware programming. Use one worker in
//! response to the panel attention signal. Serialize reset with DSI.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | SPI probe |
//! | boot | `start` | ilitek_tddi_fw_iram_upgrade |
//! | handoff | `adopt` | ili_ic_check_busy |
//! | run | `report` | ili_report_ap_mode, ili_report_gesture_mode |
//! | suspend | `command` | ili_ic_func_ctrl |
//! | recover | external reset, `start` | ili_spi_recovery |
//!
//! ## Wiring it into a kernel
//!
//! Select the CS route for the fitted panel. After
//! the board's reset pulse call [`Controller::start`] with an already
//! checked [`Firmware`]. Pass good frames to [`touch::Tracker`]. On sleep,
//! bus faults, display resets or cancelled downloads, release slots and
//! start again after resetting the adapter and panel.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "ili7807s";
pub mod config;
pub use config::{Config, Retries, Timeouts};
pub mod ctrl;
pub mod error;
pub mod firmware;
mod ice;
pub mod power;
pub use power::{Panel, Suspend};
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Command, Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use firmware::{Firmware, Info};
pub use wire::{Coordinates, Report, Resolution};
