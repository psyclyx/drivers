//! # halos-tfa98xx
//!
//! NXP/Goodix TFA986x, TFA9873 and TFA9874 speaker amplifiers: I²C
//! control, tuning containers and speaker calibration storage. These are
//! the parts without an internal DSP. Speaker protection runs on the
//! host's audio DSP.
//!
//! ## Layers
//!
//! [`regs`] holds the bit fields of each variant. [`revision`] decodes the
//! identity registers and selects the factory-recommended settings.
//! [`container`] reads the tuning file. [`ctrl`] sequences the amplifier.
//! [`calibration`] programs the speaker resistance of the TFA9873 and
//! TFA9874 and encodes the host DSP messages.
//!
//! ## Who owns what
//!
//! The caller supplies the I²C adapter, the reset line, the supply, the
//! container bytes and the bit clock. [`Controller`] holds one
//! amplifier's state. A stereo pair is two controllers. The messages in
//! a container are for the audio DSP. The caller routes them.
//!
//! ## Concurrency contract
//!
//! Control is exclusive and asynchronous. Samples travel on the serial
//! port without the driver. There is no interrupt handler: the boards
//! this follows leave the interrupt pin unused.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | tfa98xx_i2c_probe |
//! | reset | `reset` | tfa98xx_ext_reset, tfa_reset_v6 |
//! | handoff | `probe` | tfa_dev_probe, tfa_set_query_info |
//! | configure / start | `start` | tfa_dev_start, tfaRunSpeakerStartup_v6 |
//! | run | `select`, `mute`, `status` | tfaContWriteProfile_v6, tfa_dev_set_state |
//! | stop | `stop` | tfa_dev_stop |
//! | recover | `reset`, `probe`, `start` | tfa98xx_dsp_init |
//!
//! ## Wiring it into a kernel
//!
//! Enable the supply, call `reset`, then `probe`. Parse the container and
//! find the amplifier's [`container::Device`] by its address. Start the
//! serial clocks before `start` and keep them running until `stop`
//! returns: the amplifier leaves power-down only with a stable bit
//! clock. After a cancelled call, call `stop` or `reset`.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "tfa98xx";
mod bus;
pub mod calibration;
pub mod container;
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod revision;
pub use calibration::Calibration;
pub use container::{Container, Message};
pub use ctrl::{Config, Controller, State, Status, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use regs::Field;
pub use revision::{Detected, Variant};
