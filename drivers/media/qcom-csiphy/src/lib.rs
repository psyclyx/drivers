//! # halos-qcom-csiphy
//!
//! Qualcomm CSI PHY v1.2.5 and v2.4.0 camera receiver. The root is the
//! older revision, [`v24`] the one of SM8850. Supports both differential
//! D-PHY lanes and C-PHY trios, including split links of the same type.
//!
//! ## Layers
//!
//! [`wire`] checks physical mapping, shared clock ownership and counter
//! widths. [`ctrl`] sequences reset and activation. [`regs`] names
//! the lane, common, analogue and interrupt banks. [`irq`] captures
//! and acknowledges the eleven status registers. [`secure`] gates
//! selected sources with SCM lane protection.
//!
//! ## Who owns what
//!
//! The controller owns one mapped PHY. Clock and regulator votes, the
//! image decoder, capture buffers and power domains belong to the caller.
//! There is no bus mastering or DMA in this block.
//!
//! ## Concurrency contract
//!
//! One owner changes lane and interrupt enables. Route a dedicated IRQ
//! to [`IrqHandle::take_irq`] then deliver its value to
//! [`Controller::on_irq`]. Drain and synchronize handlers before reset,
//! changing the source set or releasing clocks.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | cam_csiphy_sanitize_lane_cnt |
//! | Start | [`Controller::start`] | cam_csiphy_enable_hw, cam_csiphy_config_dev |
//! | Protect | [`secure::Protected::activate`] | cam_csiphy_notify_secure_mode |
//! | Split stream | [`Controller::set_active`] | cam_csiphy_update_lane |
//! | Interrupt | [`IrqHandle::take_irq`] | cam_csiphy_status_dmp, cam_csiphy_irq |
//! | Stop | [`Controller::stop`] | cam_csiphy_disable_hw |
//!
//! ## Wiring it into a kernel
//!
//! Choose one [`Input`] per sensor, using local data lane indices in
//! transmission order. Supply the PHY window, external clocks and power,
//! then start the receiver before enabling sensor traffic. Disable the
//! source before deactivating its lanes. After interruption recover with
//! [`Controller::stop`] or a full start.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "qcom-csiphy";

pub mod ctrl;
pub mod error;
pub mod irq;
mod lanes;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod secure;
pub mod v24;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use irq::{Irq, IrqHandle};
pub use wire::{Band, Config, Input, Plan, Timeouts};
