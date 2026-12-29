//! # halos-exynos-itmon
//!
//! Samsung Exynos ITMON v2 AXI error logging, protocol and timeout monitoring.
//!
//! ## Layers
//!
//! [zuma] describes the initiators, targets and clients on ten networks.
//! [trace] decodes the two hardware log formats. [ctrl] configures and
//! services one independently powered group.
//!
//! ## Who owns what
//!
//! Supply the mapped register window and a [Group]. The platform owns
//! clocks, power, parent interrupts and responses to interconnect errors.
//! The controller keeps the last confirmed per-node program for replay.
//!
//! ## Concurrency contract
//!
//! Serialize consumers for each hardware FIFO. Unmask the interrupt after
//! [Controller::start]. Copy records with [IrqHandle::take_irq] before
//! acting on them. Quiesce the handle during reconfiguration and before
//! suspend. Serialize timeout selectors with other timeout readers.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | itmon_probe |
//! | configure | configure, set | itmon_set_nodepolicy |
//! | start | start | itmon_init |
//! | run | take_irq, frozen | itmon_pop_errlog, itmon_report_timeout |
//! | suspend | suspend, resume | itmon_pd_sync |
//! | stop | stop | itmon_en |
//! | recover | start | itmon_resume_noirq |
//!
//! ## Wiring it into a kernel
//!
//! Create one controller per data or configuration bank. Bind only powered
//! register windows. Check the pending count after popping each error and
//! keep draining with a bounded budget. The timeout capture RAM is optional.
//! The platform decides whether to isolate an offending node or escalate.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod trace;
pub mod zuma;
pub use ctrl::{Config, Controller, Detection, Irq, IrqHandle, Settings, State, Timeout};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use trace::{Cause, Direction, Frozen, Record, Transfer};
pub use zuma::{Group, Node, Path};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-itmon";
