//! # halos-qcom-rotator
//!
//! Qualcomm MDSS R3 2D rotator, downscaler and writeback engine.
//! linux: techpack/display/rotator/sde_rotator_r3.c.
//!
//! ## Layers
//!
//! [Format] maps component orders into SSPP and WB fields. [Job]
//! validates two [Image]s and an optional [Inline] handshake.
//! [Reservation] computes shared power and bus requirements. [Controller]
//! compiles the request into a bounded register program and dispatches it
//! through direct MMIO or the register DMA queues. [`scm::display`]
//! switches the secure context between protected video and preview.
//!
//! ## Who owns what
//!
//! The controller owns both MMIO capabilities, a fixed [blit::Pool]
//! of picture buffers, optional private software timestamp DMA and,
//! for secure camera work, the SD_CTRL stream descriptor.
//! Access idle buffers through [blit::Engine]. Keep their physical
//! backing and DMA mappings pinned through reset and shutdown.
//!
//! ## Concurrency contract
//!
//! Serialize the owner, including shared VBIF and MDP read-modify-write
//! operations. The read-only [IrqHandle] may run separately. Mask delivery
//! until [Controller::on_irq] acknowledges the shared line. A [Batch]
//! may retire multiple jobs from either priority.
//!
//! ## Lifecycle
//!
//! | Phase | Operation | State |
//! | --- | --- | --- |
//! | Attach and grant resources | [Controller::start] | Starting, Resetting |
//! | Tune while idle | [Controller::reserve] | Configuring |
//! | Publish and retire work | [Controller::submit], [Controller::wait] | Running |
//! | Abort both queues | [Controller::recover] | Resetting, Running |
//! | Restore grants and client fields | [Controller::stop] | Stopped |
//!
//! [Controller::run] combines admission and waiting for an isolated
//! offline operation.
//!
//! ## Wiring it into a kernel
//!
//! Supply MDSS and VBIF windows, an absolute [Resources] provider, XIN
//! identities, memory and QoS policy. Older register DMA variants need
//! a separate [SCRATCH]-byte or larger allocation. External display users
//! own the cache grant, trigger routing and flush.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod ctrl;
mod queue;
pub use ctrl::{Controller, SCRATCH, State};
pub use queue::{Batch, Irq, IrqHandle};
mod config;
pub mod error;
mod format;
mod job;
mod program;
mod vbif;
pub use program::{SLOTS, WORDS};
mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod security;
pub use config::{Capabilities, Client, Config, Interface, Limits, Mode, Qos, Remap, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use format::{Format, MAX_DIMENSION, Modifier, Packing, Pixel};
pub use job::{Field, Geometry, Image, Inline, Job, Queue, Trigger};
pub use power::{Policy, Ratio, Reservation, Resources, Vote};
/// Device name for diagnostics.
pub const DEVICE: &str = "qcom-rotator";
