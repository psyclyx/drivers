//! Google Tensor SSMT non-secure stream and cache attributes.
//!
//! ## Layers
//!
//! Shared register logic for video, accelerator and audio clients.
//! [Rule] describes the per-stream settings. [Controller] applies them.
//!
//! ## Who owns what
//!
//! A caller can own the full non-secure window, just the two VID banks,
//! or just the five cache banks. The embedding supplies MMIO views, stream
//! ownership, allowed virtual IDs and physical cache partition IDs.
//!
//! ## Concurrency contract
//!
//! Serialize updates across all clients sharing a window. Keep an
//! interrupted transition isolated until recovery.
//!
//! ## Lifecycle
//!
//! Quiesce traffic before changing any translation or partition. A
//! [`Controller`] preflights the entire rule set, captures previous words,
//! verifies each accepted write, and issues a publication barrier.
//! [`Controller::stop`] releases exactly the fields it touched. Keep the
//! client quiescent across a failed change until recovery or independent
//! isolation. Install IOMMU and second-stage mappings separately.
//!
//! Linux references include `soc/google/s2mpu/ssmt.c`, `gxp-gsx01-ssmt.c`,
//! `gxp-gsx01-ssmt.h`, `aoc_v1.c`, `bigo_slc.c` and `mfc_slc.c`.
//!
//! ## Wiring it into a kernel
//!
//! Resolve the stream IDs and cache partitions assigned to the client.
//! Prepare the associated translation domains, commit the attribute table
//! with the producers idle and enable DMA only when both are ready.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostics label.
pub const DEVICE: &str = "gs-ssmt";

mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;

pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use wire::{Aperture, Config, Coverage, Field, Mode, Policy, Rule, Setting, prefix, stream};
