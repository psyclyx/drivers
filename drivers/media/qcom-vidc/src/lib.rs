//! # halos-qcom-vidc
//!
//! Qualcomm Venus AR50 Lite controller and OX firmware sessions. The
//! register sequence and queue protocol follow Linux Qualcomm
//! `techpack/video/msm/vidc/{hfi_ar50_lt.c,hfi_common.c}`.
//!
//! ## Layers
//!
//! [`transport`] owns the command, response and debug DMA rings.
//! [`params`], [`encoder`] and [`memory`] describe video streams and
//! plan allocations. [`Controller`] sequences the [`Resources`] port
//! and demultiplexes firmware messages among bounded [`Instance`]s.
//!
//! ## Who owns what
//!
//! The controller owns the DMA mappings and borrows packet scratch.
//! Each client gets a [`SessionView`] and uses [`video::Session`] to
//! reserve, fill, inspect and release frames. Firmware-owned frames
//! stay leased across cancellation, flush and reference retention.
//!
//! ## Concurrency contract
//!
//! Serialize the controller and its sessions. Only [`IrqHandle`] can
//! run separately. Deliver snapshots in order to [`Controller::on_irq`]
//! and drain [`Controller::poll`] until empty. Do not race that path
//! against the synchronous polling fallback in a second worker.
//!
//! ## Lifecycle
//!
//! Attach, register instances and start the authenticated processor.
//! For each session open, configure, load and start. Supply destinations
//! and sources before waiting for completions. Stop, release and end
//! sessions before shutting down the core. A failed session can be
//! aborted independently. A failed core requires [`Controller::stop`].
//!
//! ## Wiring it into a kernel
//!
//! Supply a coherent or uncached [`transport::SHARED`] region, caller
//! packet scratch, an MMIO view and an authenticated [`Resources`]
//! provider. Map the firmware and authorize its address spaces outside
//! this crate. Keep all allocations pinned until shutdown succeeds.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-vidc";
pub mod error;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub mod regs;
pub use regs::Sources;
pub mod transport;
pub use transport::{Buffers, Trace};
pub mod encoder;
pub use encoder::{Control, Cvp, Deblock, Encoder, Nal, Quantizers, Rotation, Signal, Slice};
mod metadata;
pub mod params;
pub use params::{Decoder, Metadata, Pixel, Profile, Settings, Setup};
pub mod power;
pub use power::{Demand, Firmware, Policy, Resources, Step, Vote};
pub mod security;
pub use security::{Class, ContextBanks, Work, Workspace};
pub mod memory;
pub use memory::{Group, Memory, PortPlan};
pub mod session;
pub use session::{
    Change, Id, Input, Instance, Operation, Phase, Request, SessionView, Storage, Token,
};
mod ctrl;
pub use ctrl::{Config, Controller, Identity, Released, State, Timeouts, Ubwc};
mod boot;
mod irq;
mod submit;
pub use irq::{Diagnostic, Irq, IrqHandle};
mod finish;
mod retained;
pub use finish::{Event, Notice};
#[cfg(kani)]
mod proofs;
