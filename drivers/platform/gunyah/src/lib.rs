//! # halos-gunyah
//!
//! A virtual machine under the Gunyah hypervisor of Qualcomm: doorbells and
//! message queues, the client of the resource manager, and the side of the
//! mem-buf service that gives memory to other machines.
//!
//! ## Layers
//!
//! [`hyp`] has the port to the hypervisor and its error codes. [`bell`] and
//! [`queue`] are the two objects between machines. [`rm`] calls the resource
//! manager through a pair of queues. [`membuf`] answers requests for memory.
//! Message formats are in `halos-gunyah-rm`.
//!
//! ## Who owns what
//!
//! | Value | Context |
//! |---|---|
//! | [`Bell`] | any |
//! | [`Sender`], [`Receiver`] | one user at a time |
//! | [`Rm`] | control |
//! | [`Membuf`] | one thread for each partner |
//!
//! ## Concurrency contract
//!
//! [`Rm`] has one call at a time. It handles all messages that arrive
//! during the call, so its closure for events can run at any await. When no
//! call is active, the receive interrupt has to lead to [`Rm::poll`].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Rm::new`] | gh_msgq_probe |
//! | start | [`identify`], [`Rm::start`] | gh_ctrl_init, gh_rm_get_vmid |
//! | run | [`Rm::give`], [`Rm::accept`], [`Rm::poll`] | gh_rm_mem_lend, gh_rm_mem_accept |
//! | stop | [`Rm::stop`] | - |
//!
//! ## Wiring it into a kernel
//!
//! Implement [`Hypervisor`] with `hvc`. The queues of the resource manager
//! are in the device tree, all others in the reply to [`Rm::resources`].
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "gunyah";
pub mod bell;
pub mod error;
pub mod hyp;
pub mod membuf;
#[cfg(kani)]
mod proofs;
pub mod queue;
pub mod rm;
pub use bell::Bell;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use hyp::{Api, Code, Hypervisor, identify};
pub use membuf::Membuf;
pub use queue::{Receiver, Sender};
pub use rm::{Buffers, Counters, Rm, State, Timeouts};
