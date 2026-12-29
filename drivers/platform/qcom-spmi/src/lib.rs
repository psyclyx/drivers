//! # halos-qcom-spmi
//!
//! Qualcomm PMIC arbiter v5 (Holi), v7 and v8 (canoe).
//!
//! ## Layers
//!
//! [`regs`] describes the resources. [`wire`] holds PPID, command and sense
//! fields and the [`Layout`] row of each version. [`ctrl`] routes transactions. [`irq`]
//! separates synchronous PIC acknowledgement from the SPMI worker.
//!
//! ## Who owns what
//!
//! The platform maps the DT resources, selects the local execution
//! environment and owns the MPM parent. One [`Controller`] per
//! bus snapshots the firmware APID table, never rewriting channel ownership.
//!
//! ## Concurrency contract
//!
//! Clients borrow the adapter exclusively. Hard IRQ handlers call
//! [`Pic::take_irq`] or [`IrqHandle::take_irq`] for a single line. Drain
//! every event through [`Controller::on_irq`] before unmasking the parent.
//! Mask and synchronize the parent and discard the old handles before
//! changing any registration. Stale events cannot clear a new latch.
//! After cancellation or a timeout call [`Controller::recover`] to
//! drain the outstanding command. Never retry a write blindly.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | spmi_pmic_arb_probe |
//! | handoff | `start` | pmic_arb_read_apid_map_v5 |
//! | configure | `enable` | qpnpint_irq_set_type, qpnpint_irq_unmask |
//! | run | `Spmi::transfer` | pmic_arb_read_cmd, pmic_arb_write_cmd |
//! | stop | `disable`, `stop` | mask owned lines |
//! | recover | `recover` | wait for the outstanding channel |
//!
//! ## Wiring it into a kernel
//!
//! Initialize with [`Config::HOLI`] and adjust the APID count to the
//! mapped core size, or use [`Config::canoe`] for each bus with
//! [`Controller::with_capacity`]. Call [`Controller::start`]. Give clients
//! [`spmi::Peripheral`] values. Register only lines assigned to this EE.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-spmi";
pub mod ctrl;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, State, Tables, Timeouts, Windows};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Batch, Irq, IrqHandle, Pic, Source};
pub use wire::{Layout, Version};
