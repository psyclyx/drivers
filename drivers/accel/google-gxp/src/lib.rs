//! Google Callisto GXP accelerator, MCU-managed mode.
//!
//! # Layers
//!
//! [wire] plans core ELF placement, per-client slices, the shared
//! descriptor and local power states. The controller owns the sequencer,
//! both stream mapping tables and GCIP mailboxes. Resource operations
//! use [gcip_runtime::Provider], protected loading uses [gsa::Loader]
//! and [gsa::Manager], and fenced submissions use [iif::Manager].
//!
//! # Who owns what
//!
//! The caller supplies clocks and power through [Services], independent
//! physical grants, MMIO views, DMA storage, signed files and properties.
//! The controller retains exclusive DMA views until explicit teardown.
//! Keep command payloads and peer queues pinned through completion,
//! unlink or confirmed quiescence. The secure processor authenticates
//! images before the application CPU arranges DSP ELF segments.
//!
//! # Concurrency contract
//!
//! Serialize the owner, resource provider and shared fence manager.
//! Only the MMIO-only [IrqHandle] may run independently. Bind exactly
//! one handle per active line and synchronize IRQ handlers before reset.
//! Preserve pending requests on timeout. Dropping an in-progress control
//! operation requires [Controller::quiesce] before releasing memory.
//!
//! # Lifecycle table
//!
//! | Operation | Starting state | Completion |
//! |---|---|---|
//! | start | Attached or Stopped | Running |
//! | open, close, link, policy | Running | Running |
//! | quiesce | Running, failed or interrupted | Quiesced |
//! | abort | Quiesced | Quiesced |
//! | release | Quiesced with no jobs | Stopped |
//!
//! # Wiring it into a kernel
//!
//! Reserve the MCU remap, three core windows, domains and approved
//! stream indices. Supply DMA subviews and paired physical addresses
//! through [Buffers]. Acquire the GSA mailbox externally, bind the DSP
//! service and call [Controller::start]. Use [Controller::open] before
//! submission. Dispatch top halves to [Controller::on_irq], then
//! [Controller::service] and [Controller::poll]. Drain fenced results
//! before closing clients. On failure, stop all peer accesses, quiesce,
//! account for every outstanding fence and release the controller.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "google-gxp";
/// DSP processor count.
pub const CORES: usize = 3;
/// Slices in the shared firmware pool, excluding the system descriptor.
pub const SLICES: usize = 15;
/// Per-device command credit limit in gxp-vd.h.
pub const CREDITS: usize = 16;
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
pub use memory::{Arenas, Boot, Buffers, Diagnostics, Images, Memory};
mod ctrl;
pub use ctrl::{Controller, State};
mod client;
mod lifecycle;
pub use client::{Client, Context, Link};
mod submit;
pub use submit::{Completion, Dependencies, Work};
mod irq;
pub use irq::{Irq, IrqHandle, Line};
#[cfg(kani)]
mod proofs;
