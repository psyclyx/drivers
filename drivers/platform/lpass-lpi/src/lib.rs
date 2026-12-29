//! # halos-lpass-lpi
//!
//! Qualcomm LPASS Low Power Island pad multiplexer, GPIO,
//! drive strength and slew rate control.
//!
//! ## Layers
//!
//! [`regs`] defines the pad and slew windows. [`wire`] checks pad
//! geometry and computes register fields. [`ctrl`] manages mux
//! handoff, GPIO access and audio-service restarts. [`codec`] manages
//! audio pad groups and their local wake gates.
//!
//! ## Who owns what
//!
//! Supply mapped register windows and descriptors for the pins
//! delegated to this instance. The caller maintains LPASS power,
//! the hardware clock vote and snapshots across a subsystem restart.
//!
//! ## Concurrency contract
//!
//! Serialize all changes through one mutable controller. Shared
//! slew words require a single owner even when the pads have
//! different functions. GPIO operations never wait.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | lpi_pinctrl_probe |
//! | handoff | [`Controller::start`] | lpi_pinctrl_hw_vote |
//! | configure | [`Controller::configure`] | lpi_config_set |
//! | run | [`gpio::Gpio`] | lpi_gpio_get and lpi_gpio_set |
//! | stop | [`Controller::stop`] | lpi_pinctrl_remove |
//! | recover | [`Controller::offline`], [`Controller::resume`] | lpi_notifier_service_cb |
//!
//! ## Wiring it into a kernel
//!
//! Activate the LPASS clock vote before starting or resuming.
//! Read and save any pads to restore later. Configure the pad
//! selectors before starting a clocked audio link. On a DSP reset,
//! mark the controller offline without accessing hardware. Restore
//! power and call resume with the saved settings.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "lpass-lpi";
#[cfg(kani)]
mod proofs;

pub mod codec;
pub mod ctrl;
pub mod error;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Snapshot, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Direction, Pad, Pull, Setting, Settings, Slew};
