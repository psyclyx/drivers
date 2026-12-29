//! # halos-arm-ras
//!
//! Arm RAS error records for Kryo and Exynos CPUs and shared caches.
//!
//! ## Layers
//!
//! [regs] names EL1 RAS system registers. [wire] maps a MIDR and
//! a selected record to a hardware unit and error. [Controller]
//! handles Kryo handoff and power loss. [routes] maps Exynos error
//! interrupts to eligible CPUs during hotplug.
//!
//! ## Who owns what
//!
//! Supply an [arm_sysreg::ErrorSync] port pinned to the target CPU.
//! Only one Kryo CPU owns the shared configuration. Exynos firmware
//! owns all control registers. The host owns the interrupt controller,
//! recovery policy, reporting and any decision to retire memory or halt.
//!
//! ## Concurrency contract
//!
//! Serialize selector access on each CPU and assign one handler for
//! each shared bank. Quiesce handlers for power transitions and teardown.
//! [IrqHandle::take_irq] uses caller storage and never waits. Record
//! snapshots precede acknowledgement. Consume every populated slot
//! even on transport failure.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | Controller::new | kryo_cpu_erp_probe |
//! | handoff | Controller::start | init_regs_on_cpu |
//! | irq | IrqHandle::take_irq | kryo_check_l1_l2_ecc, kryo_check_l3_scu_error, dbg_snapshot_ecc_dump |
//! | resume | Controller::resume | kryo_pmu_cpu_pm_notify |
//! | recover | start, resume or stop | repeat interrupted register programming |
//! | stop | Controller::stop | kryo_cpu_erp_remove |
//!
//! ## Wiring it into a kernel
//!
//! For Kryo, handle the local fault PPI with [Source::Local] and the
//! shared SPI with [Source::Shared]. Drain [Source::All] after start
//! and resume. Call [Controller::rearm] after handling deferred reloads.
//! For Exynos, use [routes::Routes] with caller-supplied affinities,
//! then scan all records with [Source::All]. Keep a line masked if a
//! record is retained or its acknowledgement was interrupted.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod routes;
pub mod wire;
pub use ctrl::{Controller, IrqHandle, Source, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Ack, Config, Kryo, Order, Report, Syndrome, Unit};
/// Diagnostic name.
pub const DEVICE: &str = "arm-ras";
