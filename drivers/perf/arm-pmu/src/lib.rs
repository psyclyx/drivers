//! # halos-arm-pmu
//!
//! AArch64 PMUv3, DynamIQ DSU counters and architectural activity monitors.
//!
//! ## Layers
//!
//! [regs] contains system register encodings. [Access] supplies the caller's
//! MRS, MSR and ISB operations. [Layout] describes a counter or even/odd pair.
//! [Controller] implements [perf::Counters] for pinned monitoring clients.
//!
//! ## Who owns what
//!
//! Use a separate exclusive owner per CPU, and one for all CPUs attached to
//! a shared DSU. Issue accesses on the selected CPU. The host handles IRQ
//! routing, CPU affinity, scheduling and sample delivery. Firmware owns AMU
//! configuration. Stop and drain existing users before handing over a bank.
//!
//! ## Concurrency contract
//!
//! Serialize scheduling and DSU selector access. An IRQ handle only
//! acknowledges overflow. Deliver the captured bits to the controller before
//! reusing a slot or changing power state. In the interrupted-service case
//! retry with the original snapshot before doing more work.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | armpmu_alloc |
//! | handoff | start | armv8pmu_probe_pmu, dsu_pmu_probe_pmu |
//! | reset | start | armv8pmu_reset |
//! | run | add, read, remove | armv8pmu_enable_event, dsu_pmu_start |
//! | irq | take_irq, on_irq | armv8pmu_handle_irq, dsu_pmu_handle_irq |
//! | suspend | pause, resume | armpmu_pm_notify |
//! | recover | on_irq, resume, stop | replay pinned events or release |
//! | stop | stop | armpmu_stop |
//!
//! ## Wiring it into a kernel
//!
//! Start with [Config::CORE] or [Config::DSU]. Install an IRQ handler before
//! adding events. Counters are preloaded below wrap and need service within
//! one logical counter range. No userspace access is enabled. For AMU reads,
//! ensure the system grants group zero access. Disable activity discovery
//! when that interface is unavailable. Sample a [perf::Group] on the owning
//! CPU and rebaseline firmware activity counters after idle or migration.
//! [perf::Pinned] gives a firmware observer the physical index and current
//! register image of a single active programmable core counter.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod sysreg;
pub mod wire;
pub use ctrl::{Config, Controller, Id, Irq, IrqHandle, Report, Retries, State, Token};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use sysreg::Access;
pub use wire::{Detected, Event, Filter, Layout, Unit, Width};
/// Diagnostic name.
pub const DEVICE: &str = "arm-pmu";
