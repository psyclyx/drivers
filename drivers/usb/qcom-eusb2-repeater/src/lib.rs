//! # halos-qcom-eusb2-repeater
//!
//! The eUSB2 repeater inside Qualcomm PMICs such as PMIH010x. It turns the
//! low-voltage eUSB2 signals of the SoC into USB 2.0 levels.
//! linux: drivers/usb/repeater/repeater-qti-pmic-eusb2.c.
//!
//! ## Layers
//!
//! [`wire`] validates tuning values. [`Controller`] enables the block,
//! writes them and applies the workaround of the USB role.
//!
//! ## Who owns what
//!
//! The caller owns both supplies, the SPMI adapter and the USB PHY.
//! The driver owns the peripheral page.
//!
//! ## Concurrency contract
//!
//! Serialize calls with each other and with the PHY bring-up. There is no
//! interrupt and no DMA.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | eusb2_repeater_probe |
//! | start | [`Controller::start`] | eusb2_repeater_reset, eusb2_repeater_init |
//! | stop | [`Controller::stop`] | eusb2_repeater_reset |
//! | recover | `start` or `stop` again | the same |
//!
//! ## Wiring it into a kernel
//!
//! Turn on the 1.8 V supply, then the 3 V supply, call `start` with the
//! role and only then bring up the PHY. Call `start` again on a role change.
//! After stopping the PHY call `stop` and turn the supplies off in the
//! opposite order.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller, Role, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use wire::Tune;
/// Diagnostic name.
pub const DEVICE: &str = "qcom-eusb2-repeater";
