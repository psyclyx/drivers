//! # halos-qcom-bwmon
//!
//! Qualcomm BIMC bandwidth monitors v4 and v5.
//!
//! ## Layers
//!
//! [`window`] converts rates and sample windows into hardware fields.
//! [`Controller`] owns one monitor. The [`IrqHandle`] masks its local
//! sources while the owner freezes and drains all latched zones.
//!
//! ## Who owns what
//!
//! Version 5 has neither global bank nor mport: use [`Controller::v5`].
//! Supply the global and local register windows, mport, timer rate,
//! counter unit and traffic filter. Use [`Sample::peak_bytes_per_second`]
//! for external policy or bind a [Governor] for hardware zone feedback.
//! Global enable bits for other ports survive.
//!
//! ## Concurrency contract
//!
//! Serialize global IRQ enable changes across monitors. Quiesce IRQ
//! delivery around polling, reconfiguration and stop. Each delivered
//! interrupt requires [`Controller::on_irq`] or [`Controller::regulate`]
//! before the next. Finish [Governor::flush] between adaptive windows.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `v5` | bimc_bwmon_driver_probe |
//! | start | `start` | start_bw_hwmon2 |
//! | set | `configure`, `throttle` | set_hw_events, mon_set_throttle_adj |
//! | sample | `poll`, `on_irq` | get_bytes_and_clear2, bwmon_intr_handler2 |
//! | adapt | `regulate`, `Governor::flush` | get_bw_and_set_irq, icc_target |
//! | stop | `suspend`, `resume`, `stop` | suspend_bw_hwmon2, resume_bw_hwmon2, stop_bw_hwmon2 |
//!
//! ## Wiring it into a kernel
//!
//! Enable the parent clocks, construct a [`Config`], then start with
//! [`Zones`] in bytes per second. Pass a barrier implementation to the
//! owner so counter clear, local IRQ clear and global IRQ clear cannot
//! be reordered. If programming fails, call `stop` before restarting.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod governor;
pub use governor::{Decision, Governor, Tuning, Wake};
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod window;
pub use ctrl::{Controller, Irq, IrqHandle, State};
pub use error::{Error, Fault, Invalid, Result};
pub use window::{Config, Plan, Sample, Zones};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-bwmon";
