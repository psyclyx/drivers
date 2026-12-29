//! # halos-qcom-i2c-pmic
//!
//! Qualcomm QPNP register access over I²C and nested interrupts.
//!
//! ## Layers
//!
//! [`Controller`] implements [`spmi::Spmi`]. The slave ID indexes a
//! caller-supplied list of I²C clients. [`Interrupts`] owns one device's
//! summary and interrupt configuration. All child drivers operate on
//! [`spmi::Peripheral`] values.
//!
//! ## Who owns what
//!
//! The host owns the I²C controller, pin configuration and parent IRQ.
//! Lend the bus to the bridge. Use one interrupt domain per summary
//! output, with pages in the order of the hardware summary bits.
//!
//! ## Concurrency contract
//!
//! Serialize child and interrupt operations. Mask the parent in hard
//! IRQ context, then read the summary and latches with `pending` from
//! a worker. Clear child causes before calling `ack`. After a bus
//! failure or cancellation during configuration, call `restore` to
//! replay the last completed settings.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Controller::new`, `Interrupts::new` | i2c_pmic_probe |
//! | handoff | `start` | i2c_pmic_determine_initial_status, i2c_pmic_toggle_stat |
//! | configure | `configure`, `mask` | i2c_pmic_irq_bus_sync_unlock |
//! | service | `pending`, `ack` | i2c_pmic_irq_handler |
//! | sleep | `suspend`, `resume` | i2c_pmic_suspend, i2c_pmic_resume |
//! | stop | `stop` | restore firmware routing |
//! | recover | `restore` | resynchronize the page registers |
//!
//! ## Wiring it into a kernel
//!
//! The bridge can be used on its own for targets without a parent IRQ.
//! The physical bus carries a big-endian page and offset followed by
//! one to eight bytes. A repeated START separates the address and read.
//! Do not retry a partially executed data write.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Retries, Timeouts};
pub use error::{Error, Fault, Invalid, Result};
pub use hw::irq::Trigger;
pub use irq::{Interrupts, IrqConfig, Source, State};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-i2c-pmic";
