//! # pure-qcom-gdsc
//!
//! Qualcomm Global Distributed Switch Controller.
//!
//! ## Layers
//!
//! [`regs`] describes a single GDSCR. [`Controller`] owns its software
//! vote, tracks local clients, and optionally delegates automatic
//! collapse to hardware. One controller per directly mapped domain.
//!
//! ## Who owns what
//!
//! The platform supplies the register window, parent supply, any root
//! clocks and power order. The driver adopts a firmware enable as a
//! separate vote until [`Controller::sync`].
//!
//! ## Concurrency contract
//!
//! Serialize operations through the controller. Only enable hardware
//! triggering when all active clients permit idle collapse. Quiesce DMA
//! before the last release. If a transition fails or is cancelled,
//! [`Controller::restore`] reapplies the previous local state.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux gdsc-regulator.c |
//! | --- | --- | --- |
//! | attach | `new` | gdsc_get_resources |
//! | handoff | `start` | gdsc_probe, gdsc_init_is_enabled |
//! | power | `acquire`, `release` | gdsc_enable, gdsc_disable |
//! | control | `hardware` | gdsc_set_mode |
//! | stop | `sync`, `stop` | proxy sync, gdsc_disable |
//!
//! ## Wiring it into a kernel
//!
//! Start with config [`Config::DIRECT`] for ordinary GDSCs, enable
//! triggering for domains with hardware control and use [`Config::VOTED`]
//! where power status represents multiple masters.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod vote;
pub use ctrl::{Config, Controller, State, Status, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use vote::Vote;
/// Diagnostic name.
pub const DEVICE: &str = "qcom-gdsc";
