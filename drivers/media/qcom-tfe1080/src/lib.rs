//! # halos-qcom-tfe1080
//!
//! The write side of the multi-context Titan front end 1080 and of the lite
//! front end 108x (`qcom,mc_tfe1080` and `qcom,vfe-lite1080` of SM8850): the
//! write masters that put raw streams, statistics and focus data into
//! memory, and the violation interrupts of the front end.
//!
//! ## Layers
//!
//! [`wire`] holds the output tables and turns an image layout into register
//! words. [`ctrl`] owns start and stop, [`frame`] the DMA slots and their
//! retirement, [`irq`] the violation interrupts. [`regs`] names the
//! registers.
//!
//! ## Who owns what
//!
//! The controller owns the write masters of one front end and one DMA
//! buffer, cut into frame slots. The decoder in front (`halos-qcom-csid1080`)
//! owns the reset, the take-over of new addresses and the buffer-done
//! interrupt of this front end. Its user hands the done bits to
//! [`Controller::on_done`]. Clocks, power and the image processing modules
//! belong to others.
//!
//! ## Concurrency contract
//!
//! One owner calls [`Controller`]. A cloned [`IrqHandle`] runs in hard
//! interrupt context; feed its results to [`Controller::on_irq`]. Call
//! [`Controller::on_done`] for every done word, in order.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | `cam_vfe_bus_ver3_acquire_vfe_out()` |
//! | Start | [`Controller::start`] | `cam_vfe_bus_ver3_start_vfe_out()`, `cam_vfe_resource_start()` |
//! | Queue | [`Controller::submit`], [`Controller::submit_cdm`] | `cam_vfe_bus_ver3_update_wm()` |
//! | Retire | [`Controller::on_done`] | `cam_vfe_bus_ver3_handle_vfe_out_done_bottom_half()` |
//! | Stop | [`Controller::stop`] | `cam_vfe_bus_ver3_stop_vfe_out()` |
//!
//! ## Wiring it into a kernel
//!
//! Reset the decoder, [`Controller::start`], submit a frame, resume the
//! decoder, then start the sensor. After each further submit ask the decoder
//! for a register update that includes the addresses. Stop the decoder
//! first: it halts the paths that feed this front end.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "qcom-tfe1080";

pub mod ctrl;
pub mod error;
pub mod frame;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab};
pub use frame::Frame;
pub use irq::{Irq, IrqHandle, Violation};
pub use wire::{Config, Image, Layout, Port, Ports, Samples, Variant};
