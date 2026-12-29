//! # halos-exynos-pd
//!
//! Zuma runtime power domains, system clock retention and CPU power hints.
//!
//! ## Layers
//!
//! [`Domain`] and [`Unit`] describe islands and register windows.
//! [`Controller`] handles local power. [`system`] owns the suspend
//! and wake sequences. [`wire`] covers CPU slots and trusted contexts.
//! [`idle`] coordinates per-CPU and shared idle. [`suspend`] combines
//! system retention, wake masks and power statistics.
//!
//! ## Who owns what
//!
//! The host lends mapped windows and a [`syscon::Syscon`] for PMU_ALIVE.
//! It supplies distinct retention buffers per domain and the [`smccc::Monitor`]
//! service for TZPC contexts. Dependencies, voltage votes, PHY isolation,
//! device quiescence and CPU context preservation belong to the host.
//! Call the returned CPU suspend instruction outside the domain lock.
//! Clock and SYSREG windows must remain mapped across sleep.
//!
//! ## Concurrency contract
//!
//! Do not change clocks or power while saving or restoring a domain.
//! Serialize shared clock windows and PMU access. No hard IRQ work.
//! After a timeout, cancellation or firmware error, retry the pending
//! target. Completed trusted calls and restored clock sections are retained.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Controller::new` | exynos_pd_probe |
//! | handoff | `start` | pmucal_local_is_enabled |
//! | configure | `system::initialize` | pmucal_system_init |
//! | start | `set(true)` | pmucal_local_enable |
//! | stop | `set(false)` | pmucal_local_disable |
//! | idle | `idle::Controller` | exynos_cpupm_enter, exynos_cpupm_exit |
//! | system | `suspend::Controller` | exynos_pm_syscore_suspend, exynos_pm_syscore_resume |
//! | suspend | `System::prepare` | pmucal_system_enter |
//! | resume | `System::resume` | pmucal_system_exit, pmucal_system_earlywakeup |
//! | recover | retry the unfinished direction | pmucal_rae_wait |
//!
//! ## Wiring it into a kernel
//!
//! Map the banks reported by [`Domain::uses`] or [`Mode::uses`]. Set up
//! wake masks through the PMU provider before suspend. Use the firmware
//! counter from before and after sleep with [`system::early_wakeup`].
//! Alternatively lend a PMU and ACPM power counter source to the
//! suspend controller for the full sequence. The caller owns topology
//! and coordinates platform shutdown, hotplug and scheduler decisions.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
mod domain;
pub mod error;
pub mod idle;
mod layout;
mod mapping;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod retention;
mod sequences;
pub mod suspend;
pub mod system;
mod unit;
pub mod wire;
pub use ctrl::{Config, Controller, State, Timeouts};
pub use domain::Domain;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use mapping::{Bank, Banks};
pub use system::{Mode, SleepState, System, Timings};
pub use unit::Unit;
pub use wire::{Cpu, Hint};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-pd";
