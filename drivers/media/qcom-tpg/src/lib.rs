//! # halos-qcom-tpg
//!
//! Qualcomm top CSI-2 test pattern generator v1.0.1, and v1.0.4 in [`v14`].
//!
//! ## Layers
//!
//! [`wire`] encodes checked RAW image slots and waveforms. [`regs`]
//! describes generator and TOP registers. [`ctrl`] coordinates programming,
//! routing and readback.
//!
//! ## Who owns what
//!
//! The caller powers and clocks both mappings. One controller owns a
//! generator, its fixed program and a single bit of the shared TOP mux.
//! The generator emits a continuous packet stream without DMA or IRQs.
//!
//! ## Concurrency contract
//!
//! One owner serializes lifecycle transitions and holds exclusion against
//! **all** other writers of the shared mux during start and stop. Other
//! owners may change unrelated bits between the calls.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | cam_top_tpg_ver1_reserve |
//! | Configure, select and start | [`Controller::start`] | cam_top_tpg_ver1_start |
//! | Disable and restore | [`Controller::stop`] | cam_top_tpg_ver1_stop |
//!
//! ## Wiring it into a kernel
//!
//! Supply a generator MMIO mapping and the separate TOP mapping. Configure
//! a downstream decoder for the selected input, lanes and packet IDs before
//! starting the generator. Stop traffic before stopping the receiver.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "qcom-tpg";
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod v14;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use wire::{Bars, Blanking, Config, Pattern, Plan, Slot, Timeouts};
