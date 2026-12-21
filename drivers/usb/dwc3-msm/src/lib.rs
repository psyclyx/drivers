//! Qualcomm DWC3 MSM wrapper, single port with optional DBM 1.5 and GSI.
//!
//! ## Layers
//!
//! [`regs`] names the QSCRATCH, link and offload registers in the shared
//! core window. [`wire`] holds connector, wake and speed decisions. The
//! [`Controller`] owns the reset sequence, role handoff and retention.
//! [`dbm`] and [`gsi`] support independent gadget offload clients.
//!
//! ## Who owns what
//!
//! The caller maps the controller once and lends or clones handles to
//! the wrapper and Synopsys core. The core owns the event buffer at
//! interrupter zero, endpoint commands and xHCI handoff. [`Request`]s
//! ask the caller to operate those consumers, the PHYs and the platform
//! providers. Offload clients keep their own buffers pinned.
//!
//! ## Concurrency contract
//!
//! Serialize wrapper changes and core role changes. Keep DMA quiescent
//! while servicing [`Resource::Quiesced`]. Only [`IrqHandle::take_irq`]
//! may run separately, on a powered register bank. Synchronize pending
//! handlers when disabling [`Resource::PowerIrq`]. A wake from retention
//! resumes the clocks before sampling QSCRATCH.
//!
//! ## Lifecycle
//!
//! | Stage | Operation |
//! |---|---|
//! | attach | [`Controller::new`] |
//! | handoff | [`Inputs::session`] or a negotiated [`Session`] |
//! | reset | [`Controller::start`] votes clocks, pulses reset and selects PIPE |
//! | configure | PHYs and core, VBUS status, DBM reset, role, sleep mode |
//! | start / stop | child transport, interrupts and power, [`Controller::stop`] |
//! | recover | cold [`Controller::restart`] or retry [`Controller::stop`] |
//!
//! ## Wiring it into a kernel
//!
//! Resolve providers and tuning in the caller. Execute each [`Request`]
//! with a bounded async callback. A rejected request leaves the resource
//! unchanged. Forward extcon or Type-C changes to [`Controller::switch`].
//! After gadget connection call [`Controller::connected`]. Forward
//! [`Notice`] to the bus owner for remote wake. Quiesce DBM/GSI before
//! stopping the gadget or switching away from it.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
pub mod dbm;
pub mod error;
pub mod gsi;
mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wake;
pub mod wire;
pub use ctrl::{Config, Controller, Irq, IrqHandle, Request, Resource, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{
    Bandwidth, Inputs, Link, Notice, Orientation, Quirks, Revision, Role, Route, Session, Suspend,
    Wake, WakeLines,
};

/// Name in diagnostics.
pub const DEVICE: &str = "dwc3-msm";
