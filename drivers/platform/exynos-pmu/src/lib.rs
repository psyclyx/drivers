//! # halos-exynos-pmu
//!
//! Zuma Pro PMU_ALIVE.
//!
//! ## Layers
//!
//! [`regs`] is the read window. [`wire`] builds EL3 firmware operations.
//! [`ctrl`] tracks shared isolation gates, wake masks and CPU state.
//! [`restart`] records a boot mode in PMU_ALIVE and optional storage.
//! [`protected`] routes writes for shared display register banks using
//! the same privileged-register service.
//!
//! ## Who owns what
//!
//! The kernel maps PMU_ALIVE and supplies the standard Samsung monitor
//! service through [`Monitor`]. Only the monitor writes the PMU. One
//! controller serializes all votes, including shared camera PHY users.
//! Lend its [`syscon::Syscon`] interface for the other PMU_ALIVE fields.
//! Reserve the bits owned by [`Gate`] and the watchdog for their voters.
//!
//! ## Concurrency contract
//!
//! No hard IRQ work. Serialize reads from a sleep-resume worker with
//! the platform suspend path. Keep the PMU mapped across suspend.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | exynos_pmu_probe |
//! | shared registers | `syscon::Syscon` | exynos_pmu_read, exynos_pmu_write, exynos_pmu_update |
//! | watchdog | `watchdog::Router` | s3c2410wdt_noncpu_int_en, s3c2410wdt_noncpu_out |
//! | configure | `acquire` | exynos_pmu_update, rmw_priv_reg |
//! | run | `cpu_on` | pmu_cpu_state |
//! | idle | `cpuidle::exynos::Wake` | set_wakeup_mask |
//! | suspend | `prepare` | exynos_set_wakeupmask |
//! | resume | `wake_status`, `wake_mask` | exynos_show_wakeup_reason |
//! | reboot | `record_boot`, `restart::Mirror::save` | pixel_reboot_mode_set |
//! | stop | `release` | drop last PHY vote |
//!
//! ## Wiring it into a kernel
//!
//! Supply the merged DT offsets and interrupt masks in [`Config`]. Use
//! an enabled gate as a prerequisite for PHY initialization. Keep the
//! clock and power-domain dependencies enabled until after release.
//! The caller enters the requested sleep mode after [`Controller::prepare`].
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "exynos-pmu";
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod protected;
pub mod regs;
pub mod restart;
pub mod wire;
pub use ctrl::{Config, Controller, WakeMask, WakeStatus};
pub use error::{Error, Fault, Invalid, Result};
pub use smccc::Monitor;
pub use wire::{Call, Gate};
