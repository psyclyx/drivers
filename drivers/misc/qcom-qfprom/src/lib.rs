//! # halos-qcom-qfprom
//!
//! Qualcomm QFPROM corrected fuse memory, read-only.
//!
//! ## Layers
//!
//! [`Controller`] reads individual bytes or whole words and implements [`nvmem::Reader`].
//! [`holi`] and [`canoe`] describe SoC fuse fields. Callers can provide arbitrary
//! validated [`Cell`] descriptors for other dies and revisions.
//!
//! ## Who owns what
//!
//! Use the corrected read aperture and its mapped byte length. The
//! kernel controls mapping permissions and which cell values may be
//! exported. Supply a known non-0xff byte as a presence check on a bus
//! that signals removal with all ones.
//!
//! ## Concurrency contract
//!
//! All operations are independent reads. Direct methods can use a
//! shared reference. No clock transitions, programming supplies, writes
//! or interrupts are required for this aperture.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | qfprom_probe |
//! | run | read | qfprom_reg_read |
//! | run | cell | qfprom_sys_cell_read, __nvmem_cell_read |
//! | run | oem_stage | get_secureType |
//! | stop | drop | release mapping |
//!
//! ## Wiring it into a kernel
//!
//! Map the requested fuse cells and use the provider API if the consumer
//! is also used with serial memory devices. Without a presence check the
//! window has no reliable removal indicator. All-ones fields remain data.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod oem;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Access, Config, Controller};
pub use error::{Error, Invalid, Result};
pub use nvmem::Cell;
pub use wire::{canoe, holi};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-qfprom";
