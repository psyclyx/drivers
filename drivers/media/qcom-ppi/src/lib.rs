//! # halos-qcom-ppi
//!
//! Qualcomm CSI PHY protocol interface v1.0 bridge between a camera
//! receiver and its decoders.
//!
//! ## Layers
//!
//! [`wire`] encodes bridge and FIFO status. [`regs`] names the register
//! aperture. [`ctrl`] owns reset, sharing and recovery.
//!
//! ## Who owns what
//!
//! One controller owns a bridge and a fixed source format. A caller
//! can share that source across several decoder users. External power,
//! clocks, the upstream PHY and downstream CSIDs belong to the caller.
//! This block has no DMA.
//!
//! ## Concurrency contract
//!
//! The owner serializes acquisitions, releases and recovery. A cloned
//! [`IrqHandle`] may read and acknowledge a FIFO interrupt in hard IRQ
//! context. Feed snapshots to [`Controller::on_irq`]. Synchronize IRQ
//! handling before reset or clock removal.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | cam_csid_ppi_hw_probe_init |
//! | Enable | [`Controller::start`] | cam_csid_ppi_init_hw |
//! | Share | [`Controller::acquire`] | cam_csid_ppi_enable_hw |
//! | Overflow | [`Controller::on_irq`] | cam_csid_ppi_irq |
//! | Release | [`Controller::stop`] | cam_csid_ppi_disable_hw |
//!
//! ## Wiring it into a kernel
//!
//! Pass a powered mapping and the same [`csi2::Lanes`] used by the PHY
//! and CSID. Start the bridge before sensor traffic. Stop after the last
//! consumer is quiet. Recover an overflow only after quiescing all users.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "qcom-ppi";

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, IrqHandle, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use wire::Irq;
