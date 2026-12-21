//! Queue hardware shared by Google Callisto and Rio accelerators.
//!
//! ## Layers
//!
//! [Config] and [Layout] plan one coherent DMA arena. [Controller]
//! publishes descriptors, moves commands and consumes responses. [External]
//! programs a Rio context whose queues are owned by a peer processor.
//! [Telemetry] handles the separate firmware log and trace rings.
//!
//! ## Who owns what
//!
//! The caller supplies powered registers and pinned mappings at their
//! device-visible addresses. Keep command and response queues disjoint.
//!
//! ## Concurrency contract
//!
//! Serialize submissions, reverse completions and drains through the
//! owner. Only [IrqHandle] may run independently.
//! An interrupt wakes the owner, which drains until the queue is empty.
//!
//! ## Lifecycle
//!
//! Start the mailboxes before releasing the firmware processor.
//! A timeout or cancelled wait leaves all command and buffer ownership
//! intact. Resume with [Controller::finish_control] or [Controller::wait].
//! Keep the arena and every referenced client mapping pinned through
//! completion or a platform reset which also stops DMA. Shut down both
//! processors before disabling an external context.
//!
//! ## Wiring it into a kernel
//!
//! Install the device mappings and queue doorbells before releasing either
//! processor. Route each mailbox interrupt to its queue owner. Reserve
//! separate storage for the telemetry rings and drain them before shutdown.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "gcip-mailbox";

pub mod error;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
mod config;
pub mod regs;
pub use config::{Config, Layout, Port, Queue, Timeouts};
mod ctrl;
pub use ctrl::{Controller, State};
mod irq;
pub use irq::{Irq, IrqHandle};
mod queue;
pub use queue::{Event, Ticket};
mod control;
pub use control::{Pending, success};
mod external;
pub use external::{Endpoint, External, Peer};
mod telemetry;
pub use telemetry::Telemetry;

#[cfg(kani)]
mod proofs;
