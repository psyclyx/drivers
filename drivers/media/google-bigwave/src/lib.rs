//! Google Bigwave and BigOcean AV1 register jobs.
//!
//! ## Layers
//!
//! [`wire`] covers public dwords, status controls and image masks.
//! [`session`] binds an image to caller-supplied DMA mappings. [`ctrl`]
//! owns the core and both priority queues. [`irq`] handles publication,
//! shared interrupts, AXI drain and readback. [`power`] computes clock
//! and bandwidth requests. [`cache`] programs optional SSMT routes.
//! [`security`] brackets each protected frame in monitor approvals.
//!
//! ## Who owns what
//!
//! [`Controller`] owns the MMIO interface and up to 16 [`Session`] values.
//! Supply a trusted codec register compiler and [`Profile`] for each
//! session. It must describe every writable parameter and pointer in the
//! IP's private job ABI. The caller grants 32-bit DMA ranges and supplies
//! clocks, bandwidth, power, IRQ delivery and any cache partition.
//!
//! For device-only buffers use [`video::Protected`] for every allocation
//! and [`Controller::execute_protected`] for a complete transaction. For
//! split IRQs pair [`Controller::launch_protected`] with
//! [`Controller::finish_protected`] before releasing the completion.
//! Use [`Controller::stop_protected`] before returning secure leases.
//!
//! ## Concurrency contract
//!
//! Serialize owner calls. Queue at most one job per session. A single
//! running job owns the engine. [`IrqHandle::take_irq`] only samples the
//! line. Mask a positive notification until [`Controller::on_irq`]
//! acknowledges the live latch. Poll for residual AXI traffic before
//! releasing buffers. Drain IRQ work before polling, reset or shutdown.
//!
//! ## Lifecycle
//!
//! | Stage | Entry point | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | bigo_probe |
//! | Discover and quiesce | [`Controller::start`] | bigo_core_disable, bigo_wait_disabled |
//! | Bind | [`Controller::open`], [`Controller::map`] | bigo_open, bigo_map |
//! | Queue | [`Controller::enqueue`], [`Controller::next_job`] | enqueue_prioq, dequeue_prioq |
//! | Set votes | [`Policy::vote`], [`Cache::apply`] | bigo_update_qos, bigo_bypass_ssmt_pid |
//! | Submit | [`Controller::launch`] | bigo_push_regs, bigo_core_enable |
//! | Retire | [`Controller::on_irq`], [`Controller::wait`] | bigo_isr, bigo_pull_regs |
//! | Disable | [`Controller::abort`], [`Controller::stop`] | bigo_run_job |
//! | Reclaim | [`Controller::release`], [`Controller::close`] | bigo_unmap, bigo_close |
//!
//! ## Wiring it into a kernel
//!
//! Power and map the complete register image. Validate every pointer's
//! span including device overfetch. Obtain a [`Dispatch`], apply the
//! required performance and optional cache policy, then use
//! [`Controller::execute`] or the split launch and interrupt APIs.
//! [`Session::result`] includes the original IRQ status. Check
//! [`Completion::successful`] before consuming output. A failed idle
//! handshake or removal requires continued DMA isolation. Restore the
//! SSMT routes before returning cache grants or turning clocks off.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Device label.
pub const DEVICE: &str = "google-bigwave";

pub mod error;
pub mod regs;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub mod wire;
pub use wire::{Access, Capabilities, Field, Revision, Status, Work};
mod performance;
pub mod power;
pub use performance::Performance;
pub use power::{
    Bandwidth, Demand, Opp, Policy, Priority, Resources, Stream, Traffic, Vote, Votes,
};
pub mod cache;
pub use cache::{Cache, Partition};
pub mod security;
pub mod session;
pub use session::{Binding, Buffer, Id, Job, Profile, Session, Token};
pub mod ctrl;
pub use ctrl::{Config, Controller, Dispatch, Identity, State, Timeouts};
pub mod irq;
pub use irq::{Completion, Irq, IrqHandle, Outcome};

#[cfg(kani)]
mod proofs;
