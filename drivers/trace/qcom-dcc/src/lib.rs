//! # halos-qcom-dcc
//!
//! Qualcomm Data Capture and Compare v2 peripheral snapshots into local SRAM.
//!
//! ## Layers
//!
//! [`wire`] validates and packs read-only counter lists. [`regs`] describes
//! both register maps. [`ctrl`] claims, arms, drains and releases the lists.
//!
//! ## Who owns what
//!
//! The caller supplies exclusive control and SRAM mappings. Reserve
//! the partition before construction. Only pass approved, side-effect-free
//! peripheral counters. The controller retains the immutable lists, with
//! a slot lock for each armed list.
//!
//! ## Concurrency contract
//!
//! Serialize all host access, including claim and power transitions.
//! Other owners can operate disjoint lists in disjoint SRAM partitions.
//! Use worker context for capture. Quiesce CTI routing before shutdown.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `identify` | dcc_probe |
//! | start | `start` | dcc_enable |
//! | run | `capture` | dcc_sw_trigger, dcc_read_status |
//! | suspend | `suspend`, `start` | dcc_disable, dcc_enable |
//! | stop / recover | `stop` | dcc_disable |
//!
//! ## Wiring it into a kernel
//!
//! Bind counter windows from the SoC register resources. Use [`List::new`]
//! for each slot. Reserve the SRAM and source clocks before [`Controller::start`].
//! Keep them until [`Controller::stop`] succeeds. Retry stop after timeout or
//! cancellation. An ownership fault requires platform reconciliation.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, Source, State, Timeouts, Trigger};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Bus, Counters, List, Read, Size};
/// Host mapping limit in 32-bit SRAM words.
pub const MAX_WORDS: u32 = 65_536;
/// Diagnostic name.
pub const DEVICE: &str = "qcom-dcc";
