//! # halos-exynos-g2d
//!
//! Samsung standalone G2D job manager and image compositor.
//!
//! ## Layers
//!
//! [Job] describes the image composition. [Controller] schedules the
//! hardware slots. [security] adds protected buffer leases.
//!
//! ## Who owns what
//!
//! A [Controller] takes one MMIO window, the immutable [Config], an
//! array of image buffers and a command DMA allocation of [regs::BYTES]
//! per job slot.
//!
//! ## Lifecycle
//!
//! Call [Controller::start] with a [Resources] provider,
//! then [Controller::reserve] with one [Job] per simultaneous stream.
//! [Controller::submit] compiles the layer list to checked register pairs.
//! The borrowed job can be discarded on return. Image memory stays
//! pinned until [Controller::poll], [Controller::on_irq] or
//! [Controller::wait] returns its [blit::Ticket] in a [Batch].
//! [Controller::run] combines these steps for a single idle engine.
//!
//! ## Concurrency contract
//!
//! An [IrqHandle] may be copied into the external IRQ handler. It
//! samples status without consuming a job. Serialize all other calls
//! through the single controller owner. Use [blit::Engine::buffers]
//! to access CPU-owned images. [Controller::recover] aborts in-flight
//! work on a live engine. Use [Controller::stop] before returning DMA
//! buffers, or [Controller::isolated] after removal and external DMA
//! isolation. For a self-protecting engine use [Controller::protected] with
//! checked image leases and a monitor as described in [security].
//! Dropping a future or controller cannot stop the hardware.
//!
//! ## Wiring it into a kernel
//!
//! Attach one owner to the job completion and fault lines. Allocate command
//! slots in the same DMA domain used by the engine. Establish clock and
//! bandwidth votes before queueing. On removal, isolate the engine before
//! returning any buffer whose ticket was still outstanding.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod color;
mod config;
mod ctrl;
mod error;
mod format;
pub mod hdr;
mod job;
mod power;
mod program;
#[cfg(kani)]
mod proofs;
mod queue;
pub mod regs;
pub mod security;
pub use config::{Config, Family, Timeouts};
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use format::{Block, Format, Image, Modifier, Pixel, Sbwc};
pub use job::{Geometry, Job, LAYERS, Layer, ONE, Priority, Scale, Source};
pub use power::{Performance, Point, Resources, Throughput, Vote};
pub use queue::{Batch, Irq, IrqHandle, Status};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-g2d";
/// Hardware dimension limit in pixels.
pub const MAX_DIMENSION: u32 = 8192;
