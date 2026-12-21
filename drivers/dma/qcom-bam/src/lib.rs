//! Qualcomm Bus Access Manager (BAM) system DMA.
//!
//! ## Layers
//!
//! [`regs`] describes NDP and enhanced layouts. [`queue`] handles
//! native FIFO entries from [`dma::bam`]. [`irq`] isolates W1C status
//! capture. [`ctrl`] acquires and stops the pair, supervises pause and
//! resume and implements [`dma::bam::Engine`].
//!
//! ## Who owns what
//!
//! The caller supplies a local or remotely initialized BAM, two exclusively
//! assigned pipe indices, the matching EE, DMA-coherent descriptor storage
//! and ordinary per-ring shadow storage. It owns command and data mappings
//! and any command read destinations. The controller owns the ring cursors
//! and descriptor publication barriers.
//!
//! ## Concurrency contract
//!
//! One owner controls and services the pair. Serialize EE mask changes
//! with other owners in the same environment. An [`IrqHandle`] can snapshot
//! status on a separate core. Serialize IRQ capture and polling and forward
//! snapshots before consuming completions. Quiesce the top half during reset.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | bam_probe |
//! | enable | [`Controller::start`] | bam_reset, bam_check, bam_pipe_init |
//! | publish | [`Controller::submit`] | sps_bam_pipe_transfer |
//! | retire | [`Controller::poll`] | sps_bam_pipe_get_iovec |
//! | suspend | [`Controller::pause`], [`Controller::resume`] | bam_pause, bam_resume |
//! | detach | [`Controller::stop`] | bam_terminate_all |
//!
//! ## Wiring it into a kernel
//!
//! Power and authorize the BAM before starting it. Use [`Config::remote`]
//! for firmware-owned global state. Configure pipe groups for command clients.
//! Supply the pair to a [`dma::bam::Engine`] client. Poll the desired direction
//! until all entries retire. For shutdown, quiesce the peripheral first and
//! stop the pair before releasing mappings, including after cancellation.
#![no_std]
#![forbid(unsafe_code)]

/// Controller diagnostic label.
pub const DEVICE: &str = "qcom-bam";
pub mod ctrl;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod queue;
pub mod regs;
pub use ctrl::{Channel, Config, Controller, Identity, Owner, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Irq, IrqHandle};
pub use queue::{Buffer, Cursor};
pub use regs::Layout;
