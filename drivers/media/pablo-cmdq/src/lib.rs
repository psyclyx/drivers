//! Samsung Pablo common camera control block.
//!
//! ## Layers
//!
//! [Program] supplies the register image. [Controller] publishes it
//! through the common queue and decodes completion for each [Frame].
//!
//! ## Who owns what
//!
//! A [Controller] owns a powered register window and optionally its own
//! C-loader DMA arena. A [Program] enumerates one validated register
//! image. [Frame] describes a single shot or an indexed fast readout
//! burst sharing that image. The owner pins all referenced mappings
//! through [Completion] or confirmed reset.
//!
//! ## Concurrency contract
//!
//! Serialize submissions, resets and teardown. Use either IRQ delivery
//! or polling for a given submission.
//!
//! ## Lifecycle
//!
//! New controllers are [State::Attached]. Start verifies the IP version,
//! resets the queue and installs source masks. [State::Running] accepts
//! one submission at a time. Use [IrqHandle::take_irq] in the IRQ path
//! and [Controller::on_irq] on the owner, or poll through [Controller::wait].
//! A cancelled or timed out wait retains the image. Recovery resets
//! [State::Failed], an interrupted [State::Resetting] or an active unit.
//! Stop also resets the device. [State::Gone] prohibits further access.
//!
//! ## Boundaries
//!
//! The queue reserves the common register banks. Its clients select
//! verified IP and DMA profiles, own all data channels and keep the
//! platform powered. Security configuration, physical routing, private
//! tuning, clock votes and IOMMU setup belong to the caller.
//!
//! ## Wiring it into a kernel
//!
//! Use the IP version and interrupt masks for the attached block. Bind
//! the optional loader to a DMA mapping separate from image buffers.
//! Route completion and fault notifications to the queue owner.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "pablo-cmdq";

pub mod error;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub mod detail;
pub mod dma;
mod program;
pub mod regs;
pub mod wire;
pub use program::{Program, Sink, Write, loader_bytes};
mod ctrl;
pub use ctrl::{Config, Controller, Frame, Masks, Paths, Startup, State, Timeouts};
mod irq;
pub use irq::{Completion, Irq, IrqHandle};

#[cfg(kani)]
mod proofs;
