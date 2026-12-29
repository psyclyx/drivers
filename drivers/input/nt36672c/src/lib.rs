//! # halos-nt36672c
//!
//! Novatek NT36672C no-flash touchscreen over SPI.
//!
//! ## Layers
//!
//! [`firmware`] checks the vendor image before any writes. [`wire`] decodes
//! the touch packets. The paged SPI interface and bootloader live in
//! `link`. [`ctrl`] drives the lifecycle and event mailbox.
//!
//! ## Who owns what
//!
//! The caller supplies a trusted, panel-matched firmware image. A checksum
//! detects transport errors and does not authenticate an image. The SPI
//! adapter is borrowed per operation. The optional [`Panel`] worker
//! borrows the firmware for recovery.
//!
//! ## Concurrency contract
//!
//! Mask the falling-edge interrupt until ready. Dispatch [`Controller::report`]
//! from a worker with exclusive access. No I/O in hard IRQ context. Serialize
//! against display reset, which loses the firmware.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | SPI probe |
//! | reset / start | `start` | nvt_ts_check_chip_ver_trim, Download_Firmware_HW_CRC |
//! | handoff | `adopt` | nvt_get_fw_info_noflash |
//! | run | `report` | nvt_trigger_reason, nvt_get_touch_points |
//! | stop | `command` | nvt_enter_sleep, nvt_enable_black_gesture |
//! | recover | `start` | nvt_reset |
//!
//! ## Wiring it into a kernel
//!
//! Supply the matching panel firmware and SPI settings, release reset
//! and call `start`. Commit verified frames through [`touch::Tracker`].
//! After a cancelled operation or a watchdog trip, reset the bus, release
//! contacts and repeat `start`.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "nt36672c";
pub mod config;
pub mod ctrl;
pub mod error;
pub mod firmware;
mod link;
pub mod power;
pub use power::{Panel, Suspend};
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use config::{Config, Retries, Timeouts};
pub use ctrl::{Command, Controller, Crc, Info, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use firmware::Firmware;
pub use wire::Report;
