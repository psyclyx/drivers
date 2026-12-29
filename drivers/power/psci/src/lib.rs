//! # halos-psci
//!
//! Arm Power State Coordination Interface for AArch64, revisions 0.2 and 1.x.
//!
//! ## Layers
//!
//! [wire] describes standard service calls. [Controller] discovers firmware
//! capabilities, manages suspend coordination and performs CPU, idle and
//! system power transitions. [smccc::psci::Suspend] supplies the idle entry
//! interface for platform power drivers.
//!
//! ## Who owns what
//!
//! The caller owns CPU topology, wake sources, context save and restore,
//! cache coherency and all trampoline storage. Supply one [smccc::Monitor]
//! on the intended calling CPU. The controller never executes privileged
//! instructions directly.
//!
//! ## Concurrency contract
//!
//! Share the running controller by reference between CPUs using their
//! own conduits. Serialize topology changes, migration, mode switches and
//! system transitions externally. Quiesce CPU-local users before teardown.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | psci_dt_init |
//! | handoff | start | psci_probe and psci_init_smccc |
//! | configure | set_mode | psci_set_osi_mode |
//! | run | cpu_on, affinity, wait_for | cpu_psci_cpu_boot, cpu_psci_cpu_kill |
//! | idle | cpu_suspend, system_suspend | psci_cpu_suspend_enter, psci_system_suspend |
//! | stop | stop | restore initial coordination |
//! | recover | set_mode, start | retry interrupted negotiation |
//!
//! ## Wiring it into a kernel
//!
//! Provide validated [Cpu] identities and physical [Entry] addresses.
//! Coordinate secondary startup through the host's normal CPU-online
//! handshake. Affinity status reflects firmware ownership only. Calls
//! returning [core::convert::Infallible] on success leave the calling
//! context permanently. A successful system suspend resumes at the
//! entry address, outside the program flow of the call.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use arm_mpidr::Cpu;
pub use ctrl::{Config, Controller, Detected, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use smccc::{
    Version,
    psci::{Entry, Format, Kind, PowerState},
};
pub use wire::{Affinity, Hardware, Mode, Operation, Reset, Residency};
/// Diagnostic name.
pub const DEVICE: &str = "psci";
