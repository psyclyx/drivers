//! # halos-qcom-pdc
//!
//! Power domain controller (PDC): keeps watching wakeable interrupts while
//! the GIC sleeps, and forwards them to it.
//!
//! ## Layers
//!
//! [`regs`] and [`wire`] are the registers, pins and triggers.
//! [`Controller`] is the PDC of the CPUs, [`Pcie`] that of the PCIe block.
//!
//! ## Who owns what
//!
//! The controller owns the client region and the SPI configuration window.
//! Interrupts are taken, masked and ended at the GIC. The PDC has no
//! status register.
//!
//! ## Concurrency contract
//!
//! One writer. All calls but [`Controller::restore`] end at once and may
//! run in atomic context, so a kernel can put the controller behind the
//! lock of its interrupt chip.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | |
//! | configure | [`Controller::start`] | qcom_pdc_init |
//! | run | [`Controller::configure`], [`Controller::enable`] | qcom_pdc_gic_chip |
//! | resume | [`Controller::restore`] | pdc_resume |
//! | stop | [`Controller::stop`] | |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! let pin = Config::SM8850.pin(n)?;         // n from the pin controller
//! // masked at the GIC
//! let c = pdc.configure(pin, Trigger::Falling)?;
//! gic.set_trigger(pin.intid(), c.parent)?;
//! if c.clear { gic.set_pending(pin.intid(), false)?; }
//! pdc.enable(pin, true)?;
//! gic.enable(pin.intid())?;
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod ctrl;
pub mod error;
pub mod pcie;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Change, Config, Controller, State};
pub use error::{Error, Invalid, Result, Wait};
pub use pcie::Pcie;
pub use wire::{Parent, Pin, Range, Trigger};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-pdc";
