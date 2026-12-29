//! # halos-st21nfc
//!
//! ST21 and ST54 NFC controller over I²C.
//!
//! ## Layers
//!
//! [`nci`] frames packets, RF discovery and routing. [`wire`] handles
//! idle characters, [`Port`] gates I²C reads and [`Controller`] owns
//! transport and reset state. [`Session`] adds command segmentation,
//! connection credits and asynchronous notification delivery. [`observe`]
//! covers native polling reports. [`firmware`] manages approved updates.
//!
//! ## Who owns what
//!
//! The host supplies the adapter, pins, power and clock votes, firmware
//! authority and upper NFC stack. [`clock::Pad`] controls one owned PMU
//! field. Use [`nfc::Package`] to coordinate power claims and reset
//! with a secure element. Keep sensitive scratch buffers private.
//!
//! ## Concurrency contract
//!
//! Mask and acknowledge the parent IRQ, sample with [`irq::IrqHandle`]
//! and schedule a worker. One worker owns all I²C operations, including
//! the response and any interleaved traffic. Resample the input level
//! before unmasking. Keep maintenance exclusive, with the IRQ detached.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux or ST HAL |
//! | --- | --- | --- |
//! | attach | `new` | st21nfc_probe |
//! | reset | `pulse`, `pulse_shared` | ST21NFC_PULSE_RESET |
//! | maintain | `maintenance` | ft_cmd_HwReset, UpdateHandler |
//! | start | `start_on`, `wake` | CORE_RESET, CORE_INIT, ExitHibernateHandler |
//! | run | `session` or `send` and `receive` | st21nfc_dev_write, st21nfc_dev_read |
//! | sleep | `suspend`, `resume` | st21nfc_suspend, st21nfc_resume |
//! | stop | `close`, `stop` | hal_wrapper_close, worker detach |
//! | recover | `recover`, `recover_shared` | ST21NFC_RECOVERY |
//!
//! ## Wiring it into a kernel
//!
//! Create [`Config`] and a [`Buffer`]. Power the package and enable
//! clocks, reset, then use [`Port::line`] or [`Port::sample`] with
//! [`Controller::start_on`]. Call [`Controller::wake`] only on affected
//! NCI 2 firmware. Retain the managed session or hand raw packets to an
//! external owner. After interruption check [`Controller::must_reset`]
//! and [`Controller::irq_driven`] before reusing any resources.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "st21nfc";
/// ST21 standard address.
pub const ADDRESS: i2c::Addr = i2c::Addr::new(8);
/// Storage for a complete NCI packet.
pub type Buffer = [u8; nci::MAX_PACKET];
pub mod clock;
pub mod ctrl;
pub mod error;
pub mod firmware;
pub mod irq;
pub mod observe;
pub mod port;
pub use port::Port;
#[cfg(kani)]
mod proofs;
pub mod reset;
pub mod session;
pub use session::Session;
pub mod wire;
pub use ctrl::{Config, Controller, Shutdown, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
