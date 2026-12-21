//! Samsung RGBP, MCFP and YUVP camera processors.
//!
//! ## Layers
//!
//! [Config] identifies the active processor, register revision and event
//! positions. [Job] combines one typed [Stage] and optional calibration
//! tables. [Controller] owns that processor's command queue and buffers.
//!
//! ## Who owns what
//!
//! Each instance has an exclusive IP aperture. Attach with a powered,
//! clocked window plus pinned DMA buffers and optionally a C-loader
//! arena disjoint from every image. The caller owns the rest of the
//! topology, upstream synchronization, clock rates and cache routing.
//! Set up downstream readers and virtual links before enabling writers.
//! Keep shared surfaces pinned across all participating engines.
//!
//! ## Concurrency contract
//!
//! Serialize [Controller] operations. One interrupt worker may use the
//! separate [IrqHandle] and submit snapshots to [Controller::on_irq] in
//! order. Polling consumes the same W1C fields. Drain stale snapshots
//! before reusing frame IDs and before changing ownership of an IP.
//!
//! ## Lifecycle
//!
//! [Controller::start] checks the exact expected version before setup.
//! [Controller::submit] validates the register program and leases the
//! entire DMA set. [Controller::wait] or interrupt delivery releases it
//! after matching frame end. Following a fault or cancellation, quiesce
//! peers and [Controller::recover] before retrying. Following removal,
//! an external quiescence guarantee is required to reclaim mappings.
//!
//! ## Wiring it into a kernel
//!
//! Give each processor its own register and IRQ resources. Configure the
//! readers and virtual links before triggering the upstream source. Collect
//! frame completion or reset the affected pipeline before reusing images.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "exynos-be";

mod ctrl;
mod dma;
pub mod error;
pub mod events;
mod frame;
mod lookup;
pub use lookup::{Bank, Lookup, Ram};
pub mod mcfp;
mod program;
mod radial;
pub use radial::{Axis, Radial, Sensor};
pub mod regs;
pub mod rgbp;
mod tuning;
pub mod yuvp;
pub use ctrl::{Completion, Controller, IrqHandle};
pub use dma::Plane;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use events::{Block, Config, Events, Layout};
pub use frame::{Image, Input, Output, Packing, Size};
pub use pablo_cmdq::{Irq, Masks, State, Timeouts, detail::Detail};
pub use program::{Job, Stage};
pub use tuning::Table;

#[cfg(kani)]
mod proofs;
