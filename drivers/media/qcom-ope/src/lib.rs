//! # halos-qcom-ope
//!
//! Qualcomm offline image processing engine (OPE) 1.0 and 1.1.
//!
//! ## Layers
//!
//! [`regs`] maps the engine. [`wire`] validates storage formats, tuning
//! registers, stripes and CDM instructions. [`ctrl`] resets hardware.
//! [`io`] tracks exclusive DMA ownership. [`irq`] captures violations
//! and handles direct completion.
//!
//! ## Who owns what
//!
//! [`Controller`] owns one mapping and two disjoint DMA arenas, input
//! and output. The caller supplies clocks, CPAS votes, sensor-dependent
//! tuning, IOMMU mappings, a CDM dispatcher and any external DMI tables.
//! The CPU never modifies an outstanding request. A completed [`Job`]
//! owns the output until [`Controller::release`] or reset. Use
//! [`Controller::secure`] for externally assigned physical camera buffers.
//! Only device access is available in this mode. The caller maintains
//! the camera grant until every master has stopped.
//!
//! ## Concurrency contract
//!
//! Serialize owner operations. An [`IrqHandle`] snapshots and acknowledges
//! status in hard IRQ context. Queue every snapshot for
//! [`Controller::on_irq`]. Drain those snapshots before accepting a new
//! job, acknowledging CDM completion or beginning a reset.
//!
//! ## Lifecycle
//!
//! | Stage | Rust | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | cam_ope_component_bind |
//! | Secure capture input | [`Controller::secure`] | cam_ope_bus_rd_update, cam_ope_hw_mgr.c |
//! | Initialize | [`Controller::start`] | cam_ope_top_init, cam_ope_bus_rd_init |
//! | Submit | [`Controller::submit_cdm`] | cam_ope_dev_create_kmd_buf |
//! | Fault | [`Controller::on_irq`] | cam_ope_irq |
//! | Retire | [`Controller::finish_cdm`] | cam_ope_ctx_cdm_callback |
//! | Recover | [`Controller::recover`] | cam_ope_top_reset |
//!
//! ## Wiring it into a kernel
//!
//! Map the engine including the dedicated CDM aperture at relative zero.
//! Give that aperture to the dispatcher separately. Keep both alive until
//! CDM reports the final idle barrier and OPE has no undelivered faults.
//! Abort outstanding CDM work before resetting the engine. Power down
//! after [`Controller::stop`] completes. See the README for the direct path.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "qcom-ope";

pub mod ctrl;
pub mod error;
pub mod io;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;

pub use ctrl::{Config, Controller, State, Timeouts, Versions};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use io::Job;
pub use irq::{Irq, IrqHandle, ReadIrq, TopIrq, WriteIrq};
pub use wire::{
    Alignment, Chroma, Frame, Layout, Location, Pack, Pattern, Plane, Port, Pp, Read, Stripe,
    Tuning, Unpack, Work, Write,
};
