//! # halos-qcom-csid1080
//!
//! Qualcomm CSID 10.8.0, the CSI-2 decoder in front of the multi-context
//! TFE 1080 and of the lite front end (`qcom,csid1080` and
//! `qcom,csid-lite1080` of SM8850). It takes packets from a CSIPHY or a
//! test pattern generator, sorts them by virtual channel and data type and
//! forwards them to pixel paths and raw data paths.
//!
//! ## Layers
//!
//! [`wire`] holds the path tables of both variants and turns streams into
//! register words. [`ctrl`] sequences reset, start, register update and
//! stop. [`irq`] acknowledges the interrupt tree, including the buffer-done
//! word of the front end's write masters, and folds it into [`Events`].
//! [`regs`] names the registers.
//!
//! ## Who owns what
//!
//! The controller owns the receiver, all paths and the interrupt tree of one
//! decoder. Clocks, power, the PHY and the front end belong to others. The
//! decoder does no DMA. The front end's write masters report completion
//! here, so [`Events::buffers`] goes to the front end's driver.
//!
//! ## Concurrency contract
//!
//! One owner calls [`Controller`]. A cloned [`IrqHandle`] runs in hard
//! interrupt context; feed every result to [`Controller::on_irq`] in order.
//! Drain the handler before [`Controller::configure`] and
//! [`Controller::stop`], which poll the same reset status.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | `cam_ife_csid_ver2_reserve()` |
//! | Reset, program | [`Controller::configure`] | `cam_ife_csid_ver2_reset()`, `cam_ife_csid_ver2_program_rdi_path()` |
//! | Stream | [`Controller::resume`] | `cam_ife_csid_ver2_enable_csi2()`, `cam_ife_csid_ver2_enable_path()` |
//! | Next settings | [`Controller::update`] | `cam_ife_csid_ver2_reg_update()` |
//! | Events | [`Controller::on_irq`] | the `*_top_half` and `*_bottom_half` handlers |
//! | Stop | [`Controller::stop`] | `cam_ife_csid_ver2_stop()` |
//!
//! ## Wiring it into a kernel
//!
//! Map the `csid` (or `csid-lite`) range. Start the front end's write
//! masters first, then the decoder, then the PHY and the sensor. Stop in
//! the opposite order.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "qcom-csid1080";

pub mod ctrl;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use irq::{Events, Irq, IrqHandle};
pub use wire::{
    Config, Crop, Mark, Output, Path, Paths, Second, Source, Stream, Timeouts, Update, Variant,
};
