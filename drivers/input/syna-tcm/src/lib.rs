//! # halos-syna-tcm
//!
//! Synaptics TouchComm v1 over I²C or SPI and v2 over SPI.
//!
//! ## Layers
//!
//! [`endpoint`] preserves the physical packet boundaries.
//! [`wire`] frames the two protocols. [`transport`] handles responses,
//! continuations and retry sequencing. [`report`] interprets firmware's
//! object layout. [`heatmap`] expands the Google combined-report format.
//! [`gesture`] decodes the figures and fingerprint presses of the S3910.
//! [`ctrl`] owns the discovered configuration and lifecycle. [`power`]
//! adapts it to a shared IRQ and supply worker. [`dynamic`] and [`sensor`]
//! control active scanning and manual reports. [`image`], [`flash`] and
//! [`host`] validate and deliver externally selected firmware.
//!
//! ## Who owns what
//!
//! The caller supplies the adapter, power, reset, attention line and a
//! scratch buffer per operation. Reports may borrow a slice until the
//! caller reuses that buffer. No allocation or retained kernel pointers.
//!
//! ## Concurrency contract
//!
//! Acquire the adapter from its other users before starting. Mask the
//! attention interrupt during commands. Drain reports in an exclusive
//! worker, with a finite budget before rescheduling if the line stays low.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `i2c`, `with_config` | syna_dev_probe, syna_tcm_probe |
//! | identify | `identify`, `after_reset` | REPORT_IDENTIFY |
//! | update | `flash`, `download` | syna_tcm_do_fw_update, zeroflash_download_app_fw |
//! | start | `start` | syna_tcm_detect_device, syna_dev_set_up_app_fw |
//! | run | `report` | syna_dev_isr |
//! | tune | `configure` | syna_tcm_set_dynamic_config |
//! | stop / resume | `sleep`, `wake` | CMD_ENTER_DEEP_SLEEP, CMD_EXIT_DEEP_SLEEP |
//! | recover | `software_reset` and `run` or hardware reset then `start` | syna_dev_reset |
//!
//! ## Wiring it into a kernel
//!
//! Enable the required supplies and respect the controller's reset
//! and startup delays. For I²C, provide a second packet buffer for
//! concatenated headers and continuations. Choose [`Format::Extended`]
//! only for firmware requiring an explicit v1 object layout.
//! Apply verified frames via [`touch::Tracker`]. Release contacts and
//! restart after an unexpected identify, a failed session or cancellation.
//! Use [`power::Panel`] with [`touch::power::Session`] to synchronize IRQ
//! and power transitions. Firmware updates require independently trusted
//! images and target mappings. Do not begin a transfer during bus handoff
//! or when power or access may be withdrawn.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "syna-tcm";
pub mod ctrl;
pub mod dynamic;
pub mod host;
pub mod identity;
pub mod image;
pub use identity::Identity;
pub mod endpoint;
pub use endpoint::{Config, Endpoint, Format, I2cEndpoint, Retries, Timeouts};
pub mod error;
pub mod flash;
pub mod gesture;
pub mod heatmap;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod report;
pub mod sensor;
pub mod transport;
pub mod wire;
pub use ctrl::{Controller, Info, Setting, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use report::{Event, Touch};
pub use transport::Protocol;
