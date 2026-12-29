//! # halos-qcom-tfe
//!
//! Qualcomm Titan Front End 530 camera inputs, frame events and DMA.
//!
//! ## Layers
//!
//! [`wire`] describes capture routes and checked image layouts. [`regs`]
//! names the aperture. [`ctrl`] owns power-on reset and path setup,
//! [`frame`] owns DMA slots, [`irq`] acknowledges and retires frames
//! and [`tuning`] checks caller-supplied processing register programs.
//! [`dual`] couples two synchronized TFEs to one shared frame queue.
//!
//! ## Who owns what
//!
//! A controller owns one frontend and its DMA arena. [`arena::Secure`]
//! keeps device-only images and CPU-managed metadata separate.
//! Buffer leases last until [`Controller::release`] or a successful reset.
//! The caller supplies power, clocks, bandwidth, receiver setup, sensor
//! control, peer indices and any image processor tuning.
//!
//! ## Concurrency contract
//!
//! One owner serializes programming, frame access and retirement.
//! [`IrqHandle`] can acknowledge in interrupt context and snapshot the
//! last consumed addresses. Deliver snapshots in order and synchronize
//! IRQs before reset. Drain the command dispatcher before direct access.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | cam_tfe_top_reserve, cam_tfe_bus_acquire_wm |
//! | Protected capture | [`Controller::secure`] | cam_tfe_bus_can_be_secure, cam_smmu_map_stage2_buffer_and_add_to_list |
//! | Reset and configure | [`Controller::start`] | cam_tfe_reset, cam_tfe_top_start |
//! | Queue | [`Controller::submit`] | cam_tfe_bus_update_wm |
//! | Dispatch | [`Controller::submit_cdm`] | cam_tfe_top_get_reg_update |
//! | Retire | [`Controller::on_irq`] | cam_tfe_bus_bufdone_bottom_half |
//! | Stop or recover | [`Controller::stop`] | cam_tfe_deinit_hw |
//!
//! ## Wiring it into a kernel
//!
//! Map the full aperture including the leading CSID window. This driver
//! only accesses TFE offsets. Choose [`Config::layout`] or
//! [`Config::secure_layout`], provide the indicated allocations,
//! start the frontend, queue buffers, then start receiver traffic. Process
//! completion snapshots, read and release each finished frame. Quiesce
//! receiver traffic and any external dispatcher before stopping the TFE.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-tfe";
pub mod arena;
pub mod ctrl;
pub mod dual;
pub mod error;
pub mod frame;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod tuning;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use frame::Frame;
pub use irq::{Events, Irq, IrqHandle, Metrics};
pub use tuning::Block;
pub use wire::{
    Camif, Config, Format, Layout, Mode, Outputs, Path, Paths, Pattern, Pdaf, Plane, Port,
    Sampling, Stream, Sync, Timeouts,
};
