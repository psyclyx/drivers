//! # halos-gs-chipid
//!
//! Tensor chip identification and read-only calibration.
//!
//! ## Layers
//!
//! [`wire`] describes product and revision fields. [`Controller`]
//! implements the read-only [`nvmem::Reader`] service and supplies direct
//! accessors for the silicon ID and the Linux raw record.
//!
//! ## Who owns what
//!
//! The platform maps the CHIPID window and decides which clients may
//! access unique or calibration data. The controller keeps no copy of it.
//!
//! ## Concurrency contract
//!
//! All methods read immutable fields. The product word brackets each
//! record to detect removal. No writes, waits, interrupts or power votes.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | gs_chipid_early_init |
//! | run | `identify`, `unique_id` | gs_chipid_get_chipid_info |
//! | run | `raw`, `tuning` | gs_chipid_get_raw_str, gs_chipid_get_ap_hw_tune_array |
//! | stop | drop | iounmap |
//!
//! ## Wiring it into a kernel
//!
//! Provide the mapped byte count. Use [`Identity`] for public revision
//! checks. Pass [`nvmem::Cell`] descriptors at the hardware offsets for
//! individual trim or ASV fields. Discard partial output on an error.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Identity, Product};
/// Diagnostic name.
pub const DEVICE: &str = "gs-chipid";
