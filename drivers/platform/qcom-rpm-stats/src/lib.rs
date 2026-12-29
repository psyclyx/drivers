//! # halos-qcom-rpm-stats
//!
//! Qualcomm RPM sleep residency, master status and boot timing.
//!
//! ## Layers
//!
//! [`Layout`] and [`Version`] select the two independent firmware
//! formats. [`Controller`] reads sleep records. [`Masters`] reads
//! individual message RAM slots. [`Boot`] samples IMEM and MPM2.
//! [`rpmh_stats::Record`] supplies elapsed-time and residency arithmetic.
//!
//! ## Who owns what
//!
//! Each reader uses its own caller-provided mapping. Use `locate` to
//! resolve the firmware directory, then validate the reported address
//! against platform memory before mapping the record area. No reader
//! claims other RAM in a master's slot.
//!
//! ## Concurrency contract
//!
//! All reads are shared. Concurrent firmware writers can cause a
//! `Fault::Changed` result. Retry that snapshot after the update.
//! No registers need acknowledgement and no IRQ is consumed.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | locate, Controller::new | soc_sleep_stats_probe |
//! | configure | Masters::new, Boot::new | msm_rpm_master_stats_probe, mpm_parse_dt |
//! | run | read, markers, ticks | stats_show, msm_rpm_master_copy_stats, msm_timer_get_sclk_ticks |
//! | stop | drop readers | release caller mappings |
//!
//! ## Wiring it into a kernel
//!
//! Use the architecture timer frequency for RPM statistics. The slower
//! MPM2 counter and bootloader markers use their own clock. Keep the
//! mapped windows alive until all in-flight snapshots have finished.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Boot, Config, Controller, Markers, Masters, Timeouts, locate};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use wire::{Detail, Layout, Master, MasterConfig, SleepRecord, Version};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-rpm-stats";
