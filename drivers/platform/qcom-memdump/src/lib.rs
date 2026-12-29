//! # halos-qcom-memdump
//!
//! Qualcomm V2 firmware crash-record registration.
//!
//! ## Layers
//!
//! [`wire`] checks record geometry and lays out Linux-compatible tables.
//! [`Controller`] coordinates a QTEE mapping with the IMEM pointer and
//! length. [`mini`] publishes SMEM item 602 and its ELF64 layout.
//! [`rtb`] records events in the minidump's register trace buffer.
//! [`regs`] describes the referenced words.
//!
//! ## Who owns what
//!
//! The caller supplies an authorized reservation, the IMEM mapping at
//! the table pointer and a provider for the secure shared-memory bridge.
//! The host chooses the records. Firmware consumes the table and fills
//! the reserved payloads during its own crash handling.
//!
//! ## Concurrency contract
//!
//! One owner publishes each window. Hold a stable physical mapping and
//! keep the provider alive until withdrawal completes or a platform reset
//! retires every peer. Do not race a capture, bootloader or other owner.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | mem_dump_reserve_mem |
//! | configure | [`Controller::prepare`] | mem_dump_alloc |
//! | publish | [`Controller::start`] | init_memory_dump, msm_dump_data_register_nominidump |
//! | withdraw | [`Controller::stop`] | host quiesces consumers |
//! | reclaim | [`Controller::into_buffer`] | host releases reservation |
//!
//! ## Wiring it into a kernel
//!
//! Use [`wire::required`] for the contiguous allocation size. Provide
//! physical addresses valid to firmware. Map through the total-size
//! words in the parent IMEM area. Register with a QTEE host read/write
//! policy where required. Keep all crash data private to the approved
//! consumer.
#![no_std]
#![forbid(unsafe_code)]
pub mod cpu;
pub mod ctrl;
pub mod error;
pub mod mini;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod rtb;
pub mod wire;
pub use ctrl::{Config, Controller, Request, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Record, Slot};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-memdump";
