//! # halos-qcom-lpm
//!
//! Qualcomm LPM levels, RIMPS cluster timers and RPM-assisted idle.
//!
//! ## Layers
//!
//! [Config] borrows ordered level tables. [Controller] combines CPU votes
//! using [cpuidle], publishes sleep votes over [rpm::sleep], and returns
//! an unlocked [Instruction] that enters WFI or PSCI via [smccc].
//!
//! ## Who owns what
//!
//! Supply a group per CPU table, an optional timer window per group,
//! and one shared parent. The host owns the scheduler and online mask,
//! IPI checks, interrupt affinity, CPU save area and timer broadcast.
//!
//! ## Concurrency contract
//!
//! Serialize all calls on a controller under the domain lock. A single
//! CPU can be preparing while earlier voters sleep. A peer can withdraw
//! at any boundary and cancels a pending entry. Mask local interrupts
//! before the final pending check, release the lock for [Instruction::run],
//! then reacquire it to exit. Keep the same RPM and wake endpoints across
//! the transaction. Never call the wake controller's resume separately.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | lpm_levels_of_init |
//! | start | start | add_rimps_tmr_register |
//! | run | begin | cluster_prepare |
//! | configure | prepare_system | system_sleep_enter, system_sleep_update_wakeup |
//! | suspend | commit, Instruction::run | program_rimps_timer, psci_enter_sleep |
//! | resume | exit | cluster_unprepare, system_sleep_exit |
//! | recover | exit | abort on pending IPI or firmware rejection |
//! | stop | stop | release timer banks |
//!
//! ## Wiring it into a kernel
//!
//! Pass the scheduler's deadline and maximum latency to [Controller::begin].
//! Enter broadcast mode if requested. For an RPM plan, route the RPM IRQ
//! to the wake CPU, then [prepare](Controller::prepare_system) with the
//! architectural timer compare. Call [Controller::commit] immediately before
//! idle, with any pending IPI and reschedule requests. Every accepted vote
//! needs [Controller::exit], including all failed entries. Replay returned
//! edges and restore routing and broadcast state. Retry an interrupted
//! exit with the original CPU and endpoints. Use `()` for both RPM
//! endpoints to restrict selection to local modes.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use cpuidle::{Limits, Timing};
pub use ctrl::{Config, Controller, Group, Mode, Plan, Request, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{ClusterLevel, Encoding, Instruction, Level};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-lpm";
