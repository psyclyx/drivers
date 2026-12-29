//! # halos-qcom-tme
//!
//! The request channel to the Trust Management Engine, the root of trust
//! of newer Qualcomm chips.
//!
//! ## Layers
//!
//! [`wire`] describes the mailbox in shared memory. [`Controller`] brings up
//! the link, opens the channel and exchanges one message at a time. Linux
//! splits the same between `msm_qmp.c` and `tmecom.c`.
//!
//! ## Who owns what
//!
//! The caller looks up the SMEM item, binds the doorbell and decides who may
//! ask the engine for what. The controller holds both. A log buffer belongs
//! to the engine during [`Controller::log`], and for as long as the
//! controller says that a reply is [owed](Controller::owed).
//!
//! ## Concurrency contract
//!
//! One owner. Every wait looks at the memory by itself, so the interrupt only
//! has to be acknowledged at its controller. Use [`Controller::service`] for
//! one that comes while no request is running.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | qmp_edge_init, tmecom_probe |
//! | Handoff | [`Controller::start`] | __qmp_rx_worker, qmp_startup |
//! | Run | [`Controller::request`], [`Controller::log`] | tmecom_process_request, tmelog_process_request |
//! | Interrupt | [`Controller::service`] | qmp_thread_irq_handler |
//! | Stop | [`Controller::stop`] | qmp_shutdown |
//! | Release | [`Controller::into_memory`] | qmp_mbox_remove |
//!
//! ## Wiring it into a kernel
//!
//! On the SM8850 the item is number 629 of host 14, and the engine is
//! client 16 of the IPCC protocol, signal 0. Start after SMEM. The engine is
//! up by then, so do not wait for its interrupt.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-tme";
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
