//! # halos-qcom-cdm
//!
//! Qualcomm camera command dispatcher v2.1 and v2.2 with four independent
//! command-list FIFOs and inline tag completion.
//!
//! ## Layers
//!
//! [`cdm`] describes the instruction format. [`wire`] packs FIFO
//! descriptors, [`regs`] describes the aperture, [`queue`] owns DMA
//! publication, [`irq`] retires completed tags and [`ctrl`] owns resets.
//!
//! ## Who owns what
//!
//! The controller owns its mapping, a DMA arena of fixed-size command
//! slots and the in-flight ticket sequence of each FIFO. External
//! [`Upload`] buffers for indirect lists and LUTs must remain mapped and
//! immutable through completion or a successful reset. The caller owns
//! platform power, clocks, bus protection and authorization of every
//! register target.
//!
//! ## Concurrency contract
//!
//! One owner serializes publication and retirement. A separate
//! [`IrqHandle`] can acknowledge interrupts and return snapshots to that
//! owner in order. Drain IRQ handlers before reset or teardown. Polling
//! waits need exclusive access to interrupt status.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | cam_hw_cdm_component_bind |
//! | Reset and configure | [`Controller::start`] | cam_hw_cdm_init |
//! | Publish | [`Controller::submit`] | cam_hw_cdm_submit_bl |
//! | Retire | [`Controller::on_irq`] | cam_hw_cdm_work |
//! | Recover | [`Controller::recover`] | cam_hw_cdm_reset_hw |
//! | Shutdown | [`Controller::stop`] | cam_hw_cdm_deinit |
//!
//! ## Wiring it into a kernel
//!
//! Size the command arena with [`Config::bytes`]. Use a 32-bit DMA
//! mapping and cache-line-aligned slots on noncoherent machines. Supply
//! host-order command dwords, then wait for a ticket or process IRQs.
//! Drain before stopping if all work must finish. Stop resets the engine
//! and aborts outstanding lists.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "qcom-cdm";
pub mod ctrl;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod queue;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use irq::{Diagnosis, Irq, IrqHandle, Retired};
pub use queue::{Ticket, Upload};
pub use wire::{Arbitration, Config, Fifo, List, Status, Timeouts};
