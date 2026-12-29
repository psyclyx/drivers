//! # halos-psci-domain
//!
//! Idle states of CPUs and of the power domains above them, such as
//! clusters and the whole CPU subsystem, entered through PSCI. The last CPU
//! that goes idle asks for the domain states in its own `CPU_SUSPEND`.
//!
//! ## Layers
//!
//! [`table`] describes the states and domains of a chip. [`Controller`]
//! keeps the votes of the CPUs in a [`cpuidle::Tracker`] and picks states.
//! [`Plan::run`] makes the call through [`smccc::psci::Suspend`].
//!
//! ## Who owns what
//!
//! | Value | Context |
//! |---|---|
//! | [`Controller`] | all CPUs, one at a time under a lock |
//! | [`Plan`] | the CPU that goes idle, without the lock |
//!
//! ## Concurrency contract
//!
//! Hold the lock for [`Controller::enter`] and [`Controller::exit`], drop
//! it for [`Plan::run`]. A CPU may wake up between the two. The firmware
//! then refuses the domain state, and the caller hands the refusal to
//! `exit`. Mask interrupts from `enter` to `exit`, as for any idle state.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | psci_cpuidle_domain_probe |
//! | start | [`Controller::start`] | psci_dt_cpu_init_topology |
//! | idle | [`Controller::enter`], [`Plan::run`] | psci_enter_domain_idle_state |
//! | wake | [`Controller::exit`] | psci_enter_domain_idle_state |
//! | hotplug | [`Controller::set_online`] | psci_idle_cpuhp_up, psci_idle_cpuhp_down |
//! | stop | [`Controller::stop`] | - |
//!
//! ## Wiring it into a kernel
//!
//! Switch the PSCI driver to its OS initiated mode first and pass the mode
//! to `start`. Without that mode only the CPU states are used. When
//! [`Plan::domains`] has the system domain, the caller does the work of the
//! last CPU before the call: sleep votes of RPMh and the wake timer.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "psci-domain";
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod table;
pub use cpuidle::{Limits, Timing};
pub use ctrl::{Controller, Plan, State, Usage};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use table::{Domain, Idle, MAX_DOMAINS, Topology};
