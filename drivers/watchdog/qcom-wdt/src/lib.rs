//! # halos-qcom-wdt
//!
//! Qualcomm APSS watchdog timer with bark interrupt and bite reset.
//!
//! ## Layers
//!
//! [`wire`] converts timeouts and decodes counter samples. [`Controller`]
//! programs the device and implements [`watchdog::Watchdog`]. [`IrqHandle`]
//! captures an early warning without extending the reset deadline.
//!
//! ## Who owns what
//!
//! The owner maps the APSS watchdog, supplies its tick frequency and
//! routes both interrupts. It schedules refresh and decides whether a
//! bark warrants a refresh, diagnostics or reset. A separate secure-world
//! watchdog, if present, stays under firmware control.
//!
//! ## Concurrency contract
//!
//! Serialize configuration, ping and power transitions. The top half only
//! samples the status. Mask the parent before capture. Service in the
//! owner using `on_irq` and unmask after acknowledgment. Reloading the
//! counter clears the level. No automatic refresh occurs on an interrupt.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qcom_soc_wdt_probe |
//! | handoff | `snapshot` | qcom_soc_show_wdt_status |
//! | start | `start`, `configure` | qcom_wdt_init, qcom_wdt_start |
//! | run | `ping`, `on_irq` | qcom_wdt_kthread, qcom_wdt_bark_handler |
//! | suspend | `suspend`, `resume` | qcom_wdt_suspend, qcom_wdt_resume |
//! | reset | `restart`, `panic_timeout` | qcom_wdt_trigger_bite, qcom_wdt_reset_on_oops |
//! | stop | `stop` | qcom_wdt_disable |
//! | recover | `stop`, `start` | take ownership again |
//!
//! ## Wiring it into a kernel
//!
//! Use the configured service interval to start liveness checks. Feed
//! fresh responses into [`watchdog::Round`] or explicitly `ping`. An
//! armed restart returns the programmed delay. Remain in the kernel's
//! reset path and arrange a fallback if the system is still running.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Action, Config, Controller, IrqHandle, State, Suspend, Timeouts};
pub use error::{Error, Fault, Invalid, Result};
pub use wire::{Limits, Snapshot};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-wdt";
