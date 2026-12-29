//! # halos-arm-sdei
//!
//! Software Delegated Exceptions of Arm firmware or a hypervisor. An event
//! interrupts the CPU even while its interrupts are off, like an NMI. The
//! Qualcomm SM8850 uses it to get the registers of all CPUs before a
//! watchdog reset.
//!
//! ## Layers
//!
//! [`call`] has the functions of the interface, each one call through
//! [`smccc::Monitor`]. [`Controller`] keeps the events of the system and
//! brings them back when a CPU returns.
//!
//! ## Who owns what
//!
//! | Value | Context |
//! |---|---|
//! | [`Controller`] | control, one call at a time under a lock |
//! | [`call`] | the CPU in question, also inside of an event |
//!
//! ## Concurrency contract
//!
//! Private events exist once for each CPU. Calls that take a CPU number
//! have to run on that CPU, and only their firmware call matters there. An
//! event handler never touches the [`Controller`].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | sdei_probe |
//! | start | [`call::reset_cpu`] on each CPU, [`Controller::start`] | sdei_platform_reset |
//! | run | [`Controller::register`], [`Controller::enable`] | sdei_event_register, sdei_event_enable |
//! | hotplug | [`Controller::cpu_up`], [`Controller::cpu_down`] | sdei_cpuhp_up, sdei_cpuhp_down |
//! | idle, suspend | [`call::mask`], [`call::unmask`] | sdei_pm_notifier |
//! | stop | [`Controller::stop`] | sdei_reboot_notifier |
//!
//! ## Wiring it into a kernel
//!
//! The entry point is assembly of the kernel. It saves the registers that
//! the firmware does not, and leaves with [`call::complete`] or
//! [`call::resume`], which do not return.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "arm-sdei";
pub mod call;
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub use call::{Handler, Info, Status};
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
