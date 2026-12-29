//! # halos-qcom-lpg
//!
//! Qualcomm PMIC light pulse generator with a shared pattern table, either
//! 47 entries of hardware or 122 bytes run by the PMIC firmware.
//!
//! ## Layers
//!
//! [`wire`] selects the reference clock, divisors and PWM precision.
//! [`Controller`] owns the shared pattern memory and serializes the
//! channel pages. It implements [`pwm::Pwm`] on any SPMI transport.
//! [`Memory`] tells where the patterns are.
//!
//! ## Who owns what
//!
//! Supply each PWM page, its LUT origin and the optional LUT page.
//! Own the entire bank and LUT exclusively while started. Channel numbers
//! match the hardware ramp-start bit positions. The caller controls output
//! pin muxing and LED sink enables.
//!
//! ## Concurrency contract
//!
//! All bus operations take exclusive references. Pattern entries may be
//! shared while their encoded values agree. Disable users before changing a
//! shared entry. If canceled in `Changing`, recover the adapter and use
//! `stop` to gate outputs before starting again.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qpnp_get_lpg_channels |
//! | handoff | `start` | qpnp_lpg_parse_dt |
//! | configure | `wire::Clock::nearest` | __qpnp_lpg_calc_pwm_period |
//! | start | `apply` | qpnp_lpg_pwm_apply, qpnp_lpg_pwm_src_enable |
//! | stop | `stop` | qpnp_lpg_pwm_disable |
//! | recover | `stop`, `start` | reinitialize bank |
//!
//! ## Wiring it into a kernel
//!
//! Use fixed pulses for brightness and blinking. For modulated output,
//! supply duty percentages, the step duration and optional endpoint pauses.
//! The table is borrowed only until the call completes. A synchronization
//! mask restarts the selected active ramps with one hardware command.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, Memory, Output, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Clock, Ramp};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-lpg";
