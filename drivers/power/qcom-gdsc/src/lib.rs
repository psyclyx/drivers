//! # halos-qcom-gdsc
//!
//! Qualcomm Global Distributed Switch Controller.
//!
//! ## Layers
//!
//! [`regs`] describes a single GDSCR. [`Controller`] owns its software
//! vote, tracks local clients, and optionally delegates automatic
//! collapse to hardware. One controller per directly mapped domain.
//! A [`Layout`] adds the companion registers of the graphics domains.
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
//!
//! [`Config::HOLI_GPU_CX`] and [`Config::HOLI_GPU_GX`] take the graphics
//! clock controller's window. Turn CX on first and off last. Hold the GX
//! parent supply through every GX transition, including `restore`, and
//! stop the core clock before collapsing GX. The controller is the only
//! writer of its GDSCR: the graphics driver asks it for retained
//! flip-flops with [`Controller::retain`] and waits for the shared CX
//! domain to go down with [`Controller::collapsed`].
//!
//! [`canoe`] lists the domains of the SM8850 clock controllers with their
//! supplies and parents.
#![no_std]
#![forbid(unsafe_code)]
pub mod canoe;
pub mod ctrl;
pub mod error;
mod graphics;
mod layout;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod vote;
pub use ctrl::{Config, Control, Controller, Handoff, State, Status, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use layout::{Ballot, Graphics, Layout};
pub use vote::Vote;
/// Diagnostic name.
pub const DEVICE: &str = "qcom-gdsc";
