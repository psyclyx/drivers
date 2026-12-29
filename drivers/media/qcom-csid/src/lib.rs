//! # halos-qcom-csid
//!
//! Qualcomm TFE CSID 5.3.0 camera packet decoder. Maps a physical CSI-2
//! input to a cropped pixel path and up to three raw data paths.
//!
//! ## Layers
//!
//! [`wire`] checks receiver, frame and capture choices and assigns
//! channel IDs. [`ctrl`] sequences reset, stream control and recovery.
//! [`irq`] splits acknowledgement from event handling. [`stats`]
//! samples the timestamp and packet counters. [`regs`] names one
//! decoder window. [`dual`] coordinates paired IPP crops, linked frame
//! commands and joint recovery. The frontend and its writer remain separate.
//!
//! ## Who owns what
//!
//! The controller owns the receiver and its enabled paths. A separate
//! owner supplies clocks, power, routing selection, PHY, any PPI bridge
//! and the TFE. This decoder forwards pixels internally without DMA.
//!
//! ## Concurrency contract
//!
//! One owner configures and services paths. A cloned [`IrqHandle`]
//! can run in hard interrupt context. Feed every [`IrqHandle::take_irq`]
//! result to [`Controller::on_irq`] in order. Stop and drain the handler
//! around reset, halt or resume so it cannot consume a polled completion.
//! Deliver SOF interrupts before the next frame for initial frame drops.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | cam_tfe_csid_cid_reserve |
//! | Reset, setup | [`Controller::configure`] | cam_tfe_csid_init_hw |
//! | Stream | [`Controller::resume`], [`Controller::start`] | cam_tfe_csid_start |
//! | Events | [`Controller::on_irq`] | cam_tfe_csid_irq |
//! | Halt | [`Controller::halt`] | cam_tfe_csid_poll_stop_status |
//! | Recover | [`Controller::reset_path`] | cam_tfe_csid_path_reset |
//! | Shutdown | [`Controller::stop`] | cam_tfe_csid_disable_hw |
//!
//! ## Wiring it into a kernel
//!
//! Supply the first 4 KiB of the decoder and frontend aperture.
//! Derive [`Config`] from the active source, PHY index and available
//! pixel pipe. Attach and configure, prepare downstream consumers,
//! then resume before starting sensor traffic. Halt at a frame boundary
//! for normal reconfiguration. Stop the source before full reset.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "qcom-csid";

pub mod ctrl;
pub mod dual;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod stats;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use irq::{Captured, Events, Header, Irq, IrqHandle, PathIrq, Receiver};
pub use stats::{Counters, Mark, Timestamp};
pub use wire::{
    Capture, Config, Crop, Halt, Mode, Output, Path, Paths, Plan, Program, Route, Timeouts,
};
