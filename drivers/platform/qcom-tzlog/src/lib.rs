//! # halos-qcom-tzlog
//!
//! Qualcomm host-visible firmware diagnostics.
//!
//! ## Layers
//!
//! [`features`] negotiates the ABI over SCM. [`ctrl`] copies approved
//! diagnostic windows. [`diag`] checks firmware tables. [`ring`] serves
//! independent readers. [`shared`] owns coherent QSEE service buffers.
//!
//! ## Who owns what
//!
//! The kernel authorizes consumers and validates and maps IMEM-advertised
//! diagnostic regions. Only use pages exported to HLOS by the platform.
//! Supply any required shared-memory bridge lease.
//!
//! ## Concurrency contract
//!
//! A reader owns its own scratch buffer and cursor. Firmware can publish
//! at any time. Retry a changed snapshot with a fresh copy. Serialize SCM
//! operations. Preserve a pending or registered allocation until firmware
//! reset and the end of all secure-world accesses.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Features::query`, `new` | tzdbg_get_tz_version |
//! | start | `start`, `Shared::register` | tz_log_probe |
//! | read | `snapshot`, `Shared::applications`, `Shared::export` | tzdbgfs_read |
//! | stop | `stop` | tz_log_remove |
//! | reclaim | `Shared::after_reset` | host confirms firmware reset |
//!
//! ## Wiring it into a kernel
//!
//! Use a controller for each authorized monitor and hypervisor window.
//! Protected monitor logs require opaque export. Keep firmware bytes
//! private to the approved consumer. Discard scratch storage on error.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod diag;
pub mod error;
pub mod features;
#[cfg(kani)]
mod proofs;
pub mod ring;
pub mod shared;
pub use ctrl::{Config, Controller, State};
pub use diag::{Count, Cpu, Header, Interrupt, Snapshot, Source, Vm};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use features::Features;
pub use ring::{Cursor, Progress, Ring, Width};
pub use shared::{Ownership, Shared, Target};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-tzlog";
