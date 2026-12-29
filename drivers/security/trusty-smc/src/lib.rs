//! # halos-trusty-smc
//!
//! Trusty secure monitor, FF-A memory ownership, shared log and CPU priorities.
//!
//! ## Layers
//!
//! [`wire`] implements the Trusty call ABI. [`ffa`] implements Arm FF-A v1.0
//! memory sharing. [`Controller`] implements [`trusty::Trusty`] over a caller's
//! [`smccc::Monitor`]. [`Worker`] handles concurrent per-CPU NOPs.
//!
//! ## Who owns what
//!
//! The caller pins physical pages and assigns CPU-local conduits. A controller
//! owns the mailbox pair, grant table, API version and continuation state.
//! Services retain IDs until unregister and reclaim have both succeeded.
//!
//! ## Concurrency contract
//!
//! Serialize standard calls, including retries. Keep the invoking thread on the
//! same CPU. Use [`Events`] to mask local interrupts around the exception and
//! service completion notifications. Independent workers may issue NOPs.
//! A cancelled call with a pending request must resume that request.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Controller::new` | trusty_probe |
//! | handoff | `Controller::start` | trusty_init_api_version |
//! | configure | `Trusty::share` | trusty_transfer_memory |
//! | start | `Controller::call_with` | trusty_std_call32 |
//! | stop | `Controller::stop` | trusty_remove |
//! | recover | repeat pending request | SMC_SC_RESTART_LAST |
//!
//! ## Wiring it into a kernel
//!
//! Supply a physical SMC conduit and distinct aligned TX and RX pages. Enumerate
//! IRQs per class, mask non-doorbells in the host IRQ controller, enqueue a NOP
//! and restore the line at the next call. Reclaim memory before unmapping the
//! mailboxes. Keep pages pinned after an uncertain result until a hardware reset.
#![no_std]
#![forbid(unsafe_code)]
mod call;
mod ctrl;
pub mod error;
pub mod ffa;
#[cfg(kani)]
mod proofs;
pub mod shared;
pub mod wire;
pub use call::{Events, Irq, IrqHandle, IrqKind, Progress, Worker};
pub use ctrl::{Config, Controller, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
/// Diagnostic name.
pub const DEVICE: &str = "trusty-smc";
