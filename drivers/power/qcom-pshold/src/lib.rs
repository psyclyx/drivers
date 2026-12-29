//! # halos-qcom-pshold
//!
//! Qualcomm PS_HOLD, retained IMEM restart codes and Gen2/Gen3 PON reset routes.
//!
//! ## Layers
//!
//! [wire] defines hardware actions and reboot codes. [storage] selects
//! an optional PMIC spare field or a separate NVMEM cell. [Controller]
//! programs the PMICs, then issues a separate terminal power request.
//!
//! ## Who owns what
//!
//! Supply separate mappings for PS_HOLD and the IMEM reason word,
//! the system PON page first, any secondary pages, an SPMI adapter
//! and a secure call provider. The caller selects a reset reason,
//! quiesces affected devices and decides whether to request shutdown.
//!
//! ## Concurrency contract
//!
//! Reserve all reset fields and the retained reason for the entire
//! transaction. Do not perform a PMIC reset or change power sources
//! between prepare and issue. Keep the SPMI bus powered through rollback.
//! No IRQ work or per-CPU state.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | msm_restart_probe |
//! | handoff | start | qpnp_pon_probe |
//! | configure | prepare | msm_restart_prepare and qpnp_pon_system_pwr_off |
//! | run | issue | deassert_ps_hold |
//! | stop | stop | detach without resetting |
//! | recover | cancel | restore firmware settings before issue |
//!
//! ## Wiring it into a kernel
//!
//! Use [Config::single] for a single PON, or supply the complete route
//! table. Use [Storage::spare] for SOFT_RB_SPARE or [Storage::cell]
//! for a writable reason cell on the same bus. Retry an interrupted
//! preparation or cancel it after bus recovery. Once [Controller::issue]
//! has started there is no rollback. Execution normally ends before
//! [Controller::wait] returns.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
mod pon;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod storage;
pub mod wire;
pub use ctrl::{Config, Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use pon::Causes;
pub use storage::{Spare, Storage};
pub use wire::{Action, Mode, Pmic, Reason, Request, Routes, Trigger};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-pshold";
