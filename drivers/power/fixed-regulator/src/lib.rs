//! # halos-fixed-regulator
//!
//! Fixed-voltage or switch-only supplies with an optional GPIO enable.
//!
//! ## Layers
//!
//! [Config] holds the voltage and gate behavior.
//! [Controller] applies power transitions, [Port] lends the controller as
//! a binary [regulator::Level] provider.
//!
//! ## Who owns what
//!
//! The caller supplies polarity, voltage, boot and always-on policy and
//! the minimum startup and off-to-on delays. Configure the pin as an
//! output before handoff. Supply the same gate and bus on every call.
//!
//! ## Concurrency contract
//!
//! Use one owner for each physical gate. Use [regulator::Manager] for
//! independent consumers. Serialize calls and keep the pin accessible during
//! handoff and recovery. No GPIO reads are required.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | reg_fixed_voltage_probe |
//! | handoff | start | enabled_at_boot |
//! | start | set_enabled | regulator_enable |
//! | run | port | fixed_voltage_ops |
//! | stop | stop | regulator_disable |
//! | recover | set_enabled | reapply the requested level |
//!
//! ## Wiring it into a kernel
//!
//! Pass [gpio::output::Local] for an MMIO pin controller. A bus-backed
//! output may share the consumer's transport. Hard-wired supplies use
//! [Config::wired] and an empty provider. Retain an explicit boot vote
//! when other users share a boot-enabled gate.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub use ctrl::{Config, Controller, Port, State, Timing};
pub use error::{Error, Fault, Invalid, Result};
/// Diagnostic name.
pub const DEVICE: &str = "fixed-regulator";
