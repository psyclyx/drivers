//! # halos-qcom-secure-buffer
//!
//! Batched VM ownership transfers for contiguous and scatter-gather
//! physical buffers. Linux reference: drivers/soc/qcom/secure_buffer.c.
//!
//! ## Layers
//!
//! [`Vm`] names the firmware IDs. [`Config`] supplies the vendor permission
//! profile and transfer limits. [`Controller`] tracks the confirmed
//! assignment of every section. [`scm::memory`] publishes the assignment
//! lists through a caller-supplied [`scm::Scm`] conduit.
//!
//! ## Who owns what
//!
//! The caller reserves and pins the pages and chooses authorized VM lists.
//! This controller retains a disjoint DMA descriptor buffer and borrows
//! the section and grant tables. The secure monitor decides each transfer.
//! The caller owns page metadata, client quiescence and CPU cache maintenance
//! for the data pages.
//!
//! ## Concurrency contract
//!
//! Serialize transitions through one controller. Quiesce every user of the
//! pages and retain all mappings until a stable assignment is reached.
//! If a call fails or is cancelled, quarantine its entire batch until
//! [`Controller::resolve`] or a verified external restoration.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | qcom_secure_buffer_probe |
//! | Plan | [`Config::batches`], [`Controller::begin`] | get_batches_from_sgl |
//! | Assign | [`Controller::assign`], [`Controller::step`] | hyp_assign_table, hyp_assign_phys |
//! | Check | [`Controller::page_accessible`] | page_accessible |
//! | Recover | [`Controller::resume`], [`Controller::rollback`] | batched_hyp_assign |
//! | Stop | [`Controller::stop`] | hyp_assign_table back to original owners |
//!
//! ## Wiring it into a kernel
//!
//! Use page-aligned physical ranges and a separate monitor-visible
//! descriptor buffer. The original grant list must match firmware state.
//! A single [`scm::memory::Region`] covers the contiguous case. Mirror
//! confirmed permissions into platform page accounting before restoring
//! access. Refuse CPU use while [`Controller::pending`] is present.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-secure-buffer";
#[cfg(kani)]
mod proofs;

mod ctrl;
pub mod error;
mod plan;
mod vm;
pub use ctrl::{Controller, Outcome, State};
pub use error::{Error, Fault, Invalid, Result};
pub use plan::{Batch, Batches, Config};
pub use vm::Vm;
