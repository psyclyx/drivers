//! # halos-exynos-bcm
//!
//! Exynos firmware bus cycle monitor and PPMU counters.
//!
//! ## Layers
//!
//! [wire] encodes BCM commands. [perf] allocates events for an IP.
//! [dump] views interval or accumulated samples after synchronization.
//! [Controller] owns the physical trace buffer and monitoring state.
//!
//! ## Who owns what
//!
//! Supply a reserved buffer with the physical address seen by DBGC and
//! exclusive access to a five-word [ipc::Rpc] bound to [NAME]. Select
//! the IP count, enabled bitmap, measurement policy and filters from the
//! platform resources. The transport owns its command deadlines.
//!
//! ## Concurrency contract
//!
//! Serialize all BCM clients, including power-domain notifications and
//! suspend. Keep memory mapped across cancelled waits and failures. Drain
//! a pending transport ticket before recovery. Only read firmware memory
//! using the returned [Samples] view. Do not release it until monitoring
//! is stopped and the firmware channel is closed or reset.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | exynos_bcm_dbg_probe |
//! | handoff | `status` | exynos_bcm_dbg_run_ctrl |
//! | configure | `configure` | exynos_bcm_dbg_early_init |
//! | start | `start` | exynos_bcm_dbg_start |
//! | run | `group`, `snapshot` | platform_pmu_enable, platform_pmu_read |
//! | suspend | `suspend`, `resume` | exynos_bcm_dbg_str |
//! | stop | `stop` | exynos_bcm_dbg_stop |
//! | recover | `recover` | platform_pmu_reset |
//!
//! ## Wiring it into a kernel
//!
//! Open the BCM plugin. Call [Controller::configure] with the timer stopped.
//! Program any per-IP overrides before starting. One snapshot covers all
//! counters, including disabled rows, in accumulator mode. In interval
//! modes, stop before inspecting the sample buffer.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod dump;
pub mod error;
pub mod perf;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller, State};
pub use dump::{Sample, Samples};
pub use error::{Error, Fault, Invalid, Result};
pub use perf::{Counter, Event, Group};
pub use wire::{Events, Field, Filter, Mode, Other, Others, Profile, Target, Value};
/// DBGC plugin name.
pub const NAME: [u8; 4] = *b"BCM\0";
/// Transport width, including command header.
pub const WORDS: usize = 5;
/// Diagnostic name.
pub const DEVICE: &str = "exynos-bcm";
