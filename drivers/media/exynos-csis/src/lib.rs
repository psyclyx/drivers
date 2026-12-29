//! # halos-exynos-csis
//!
//! Samsung CSIS camera link, packet routing and interrupt service.
//!
//! ## Layers
//!
//! [`wire`] validates the physical link and derives output and interleave
//! fields. [`regs`] describes one receiver. [`irq`] services per-lane,
//! per-channel and summary events. [`ctrl`] sequences reset, shadow,
//! lane enable, quiescence and recovery.
//!
//! ## Who owns what
//!
//! One [`Controller`] owns a link register window, receiver state and
//! output routes. The integration layer owns power, the analog PHY,
//! sensor and downstream consumers. There are no DMA buffers here.
//!
//! ## Concurrency contract
//!
//! Use one owner per receiver. Mask and drain the IRQ before reset,
//! shutdown or switching between polling and split service. An
//! [`IrqHandle`] needs no owner access. Deliver each snapshot once to
//! [`Controller::on_irq`]. Use [`IrqHandle::events`] for the separate
//! case where another owner runs the link and lends four IRQ banks.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | CSI probe |
//! | Program | [`Controller::prepare`] | csi_hw_reset, csi_hw_s_config |
//! | Enable | [`Controller::enable`] | csi_hw_enable |
//! | Receive | [`Controller::poll`] | csi_hw_g_irq_src |
//! | Stop | [`Controller::stop`] | csi_hw_disable |
//!
//! ## Wiring it into a kernel
//!
//! Derive a [`csi2::Link`] once and use it to configure the receiver
//! PHY and CSIS link. Prepare downstream storage and image processing
//! before enabling the link and sensor. Quiesce the source before
//! stopping CSIS and releasing clocks and PHY power.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "exynos-csis";
pub mod ctrl;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use irq::{Irq, IrqHandle, Metrics, Receiver, Summary};
pub use wire::{
    Config, Decompress, Interleave, Options, Parallel, PhyStatus, Pixels, Plan, Revision, Stream,
    Timeouts, Words,
};
