//! Google Rio Edge TPU, privileged runtime and standard VII.
//!
//! # Layers
//!
//! [wire] derives the remap, telemetry rings and external queue pages.
//! [gcip_mailbox] owns the KCI, VII and DSP queue registers. The
//! controller owns the local sequencers, two SSMTs, firmware state,
//! client grants, offload reservations and completion credits.
//!
//! # Who owns what
//!
//! The kernel supplies MMIO views, approved ranges, wake and power
//! references, a GSA loader and a manager session bound to the TPU.
//! It keeps all remap and payload pages pinned across timeouts. DSP
//! access to an external queue ends only after unlink or peer reset.
//!
//! # Concurrency contract
//!
//! Serialize the controller, platform leases and fence manager. Bind
//! one MMIO-only IRQ handle per line. Quiesce IRQ handlers before
//! teardown. Keep a cancelled request's resource provider and secure
//! session available for explicit recovery.
//!
//! # Lifecycle table
//!
//! | Operation | Requires | Completes in |
//! | --- | --- | --- |
//! | start | Attached or Stopped | Running |
//! | open, connect, policy | Running | Running |
//! | quiesce | Running or interrupted | Quiesced |
//! | release | Quiesced and no outstanding work | Stopped |
//!
//! # Wiring it into a kernel
//!
//! Map the caller-selected register windows, reserve code and a shared
//! pool matching the signed image, then grant each host-visible page.
//! Start the controller, open a client and use the standard VII queues.
//! Service reverse KCI, the software watchdog and both IRQ lines.
//! Drain client work, unlink peers, close contexts, then stop.
//! After a fault, quiesce first and resolve all outstanding tickets
//! before releasing mappings and returning DMA to the allocator.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Device name for diagnostics.
pub const DEVICE: &str = "google-edgetpu";
/// Number of Rio cores.
pub const CORES: usize = 2;
/// Outstanding VII operations allowed per client.
pub const CREDITS: usize = 8;
pub mod error;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
mod config;
mod quirks;
pub mod regs;
pub mod wire;
pub use config::{Config, Registers, Retries, Services, Silicon, Timeouts};
mod power;
pub use power::{Detected, Snapshot};
mod memory;
pub use memory::{Boot, Buffers, Hardware, Memory, Queues, Rings};

mod ctrl;
pub use ctrl::{Controller, State};
mod control;
pub use control::Policy;
mod client;
pub use client::{Client, Context};
mod peer;
pub use peer::{Link, Offload};
mod submit;
pub use submit::{Completion, Work};
mod irq;
pub use irq::{Irq, IrqHandle, Line};

mod lifecycle;

#[cfg(kani)]
mod proofs;
