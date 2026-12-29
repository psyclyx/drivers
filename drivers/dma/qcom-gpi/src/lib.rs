//! # halos-qcom-gpi
//!
//! Qualcomm GPI serial DMA channel pairs.
//!
//! ## Layers
//!
//! [`wire`] encodes serial programs and decodes events. [`queue`] owns
//! DMA memory. [`ctrl`] controls one execution-environment instance.
//! [`irq`] acknowledges and snapshots interrupts.
//!
//! ## Who owns what
//!
//! The platform assigns one free GPI instance, a GENI protocol and a
//! serial engine index. Its execution environment must already be loaded.
//! The controller owns both channels and the shared event queue. Payload
//! mappings, power, pinmux and clocks belong to the client.
//!
//! ## Concurrency contract
//!
//! Serialize one transaction at a time per channel pair. Hand off an
//! IRQ handle only while running. Retire it before issuing any channel
//! commands. Drain or halt the channels before reclaiming DMA mappings.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | gpi_of_dma_xlate, gpi_alloc_ring |
//! | handoff | `start` | gpi_config_interrupts |
//! | configure | `start` | gpi_alloc_ev_chan, gpi_alloc_chan |
//! | start | `start` | gpi_start_chan |
//! | run | `submit`, `poll` | gpi_queue_xfer, gpi_process_events |
//! | suspend | `pause`, `resume` | gpi_pause, gpi_resume |
//! | stop / reset | `stop` | gpi_free_chan_resources |
//! | recover | `stop`, `start` | gpi_reset_chan |
//!
//! ## Wiring it into a kernel
//!
//! Map an instance using [`regs::instance`]. Supply three nonoverlapping
//! DMA rings. Expose the controller as [`dma::gpi::Engine`] to a serial
//! client, or drive it directly. Use [`Controller::execute`] for a bounded
//! polled transaction. On cancellation or failure keep all buffers pinned,
//! retire any top half and stop the pair before reconfiguring it.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod queue;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, State, Timeouts, UartCommand};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Irq, IrqHandle};
pub use queue::{Buffers, QueueState, Queues};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-gpi";
