//! # halos-qcom-jpeg
//!
//! The JPEG encoder and the JPEG scaler DMA of the Qualcomm camera
//! subsystem, revision 780 (`qcom,cam_jpeg_enc_780` and
//! `qcom,cam_jpeg_dma_780` of SM8850).
//!
//! ## Layers
//!
//! [`wire`] holds the register rows of both blocks and checks register
//! programs, [`ctrl`] runs resets, passes and aborts, [`regs`] names the
//! registers.
//!
//! ## Who owns what
//!
//! The controller owns the block and, during a pass, both buffers. The
//! caller owns the program: formats, tables and DMA addresses are words
//! that the camera user space produces and no open source explains.
//! Clocks, power and bandwidth votes belong to the camera power driver.
//!
//! ## Concurrency contract
//!
//! One owner calls [`Controller`]. A cloned [`IrqHandle`] runs in hard
//! interrupt context, and its results go to [`Controller::on_irq`] in
//! order. [`Controller::prepare`], [`Controller::wait`] and
//! [`Controller::abort`] read the status themselves: mask or synchronize
//! the interrupt line around them.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | `cam_jpeg_enc_probe()`, `cam_jpeg_dma_probe()` |
//! | Reset | [`Controller::prepare`] | `cam_jpeg_enc_reset_hw()`, `cam_jpeg_dma_reset_hw()` |
//! | Program | [`Controller::load`], [`Program::commands`] | `cam_jpeg_process_next_hw_update()` |
//! | Run | [`Controller::launch`] | `cam_jpeg_enc_start_hw()`, `cam_jpeg_dma_start_hw()` |
//! | Finish | [`Controller::on_irq`], [`Controller::wait`] | `cam_jpeg_enc_irq()`, `cam_jpeg_dma_irq()` |
//! | Abort | [`Controller::abort`] | `cam_jpeg_enc_stop_hw()`, `cam_jpeg_dma_stop_hw()` |
//!
//! ## Wiring it into a kernel
//!
//! Power the camera domain, then for each pass: `prepare`, load the
//! program, `launch` with the buffers, wait. A two-plane scale is two
//! passes of the DMA with the same buffers.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "qcom-jpeg";

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Buffers, Controller, Finished, Irq, IrqHandle, State};
pub use error::{Error, Fault, Invalid, Result, Vocab, Wait};
pub use wire::{Block, Program, Timeouts};
