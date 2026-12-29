//! # halos-coresight-cti
//!
//! Arm CoreSight Cross Trigger Interface for a trace matrix.
//!
//! ## Layers
//!
//! [`Wiring`] describes connected and reserved signals. [`Routes`]
//! retains the trigger-channel associations. [`Controller`] programs
//! one interface. [`regs`] names the CTI register page.
//!
//! ## Who owns what
//!
//! The host owns signal routing outside the CTI, local power,
//! authorization and any CPU affinity. Pass only trigger masks assigned to
//! this trace path. Firmware-reserved signals stay filtered.
//!
//! ## Concurrency contract
//!
//! Serialize all users of a component, including interrupt handlers.
//! Associate a trigger/channel pair once for all users. Remove it after
//! the last releases it. The host handles acknowledgment of downstream
//! devices before clearing a CTI interrupt.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new, with_identity, identify | cti_probe, cti_set_default_config |
//! | configure | start, connect, disconnect, gate | cti_enable_hw, cti_channel_trig_op |
//! | run | drive, acknowledge, status | cti_channel_setop, cti_write_intack |
//! | stop | suspend, stop | cti_disable_hw, cti_cpu_pm_notify |
//! | recover | resume | cti_cpuhp_enable_hw, cti_write_all_hw_regs |
//!
//! ## Wiring it into a kernel
//!
//! Give each CTI one authorized 4 KiB aperture. Start with sources
//! quiescent. Configure the receiving output first, then the sending
//! input. Stop in reverse order. Suspend before the component's clock
//! or power domain is removed. Resume restores routing, channel gates
//! and held software levels. Pulses and acknowledgments are never replayed.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Caps, Direction, Drive, Layout, Routes, Status, Wiring};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-cti";
