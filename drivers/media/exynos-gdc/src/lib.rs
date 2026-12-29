//! # halos-exynos-gdc
//!
//! Samsung GDC 10 and 11 geometric distortion correction.
//!
//! ## Layers
//!
//! [Format] maps sample packing and compression to checked storage
//! requirements. [Scale] normalizes the displacement grid. [Controller]
//! composes one register image for either APB or C-loader submission.
//!
//! ## Who owns what
//!
//! The caller maps the IP region and supplies pinned buffers. The
//! controller implements [blit::Engine] and owns all DMA leases. Grid
//! memory is borrowed synchronously, then available for reuse.
//!
//! ## Concurrency contract
//!
//! Serialize all requests. The only independent operation is
//! [IrqHandle::take_irq]. Deliver each returned snapshot to
//! [Controller::on_irq] once, in order. Drain queued events before
//! resetting or reusing a frame ID.
//!
//! ## Lifecycle
//!
//! Start, submit and wait or poll. A stalled frame may be reset with
//! [Controller::recover]. Stop before reclaiming mappings. A removed
//! device requires the caller to confirm quiescence externally.
//!
//! ## Wiring it into a kernel
//!
//! Supply the revision, clocks, reset domain, IOMMU mappings, optional
//! VOTF peers, interrupt transport and lens-specific displacement grids.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "exynos-gdc";

mod ctrl;
pub mod error;
mod format;
mod geometry;
mod job;
pub mod regs;
mod revision;
pub use ctrl::{Completion, Controller, IrqHandle};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use format::{Format, Image, Pixel, Target};
pub use geometry::{EDGE, Grid, POINTS, Scale, Warp};
pub use job::Job;
pub use pablo_cmdq::{Irq, Masks, State, Timeouts};
pub use revision::{Config, Revision};

#[cfg(kani)]
mod proofs;
