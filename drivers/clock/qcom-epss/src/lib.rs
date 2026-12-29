//! # halos-qcom-epss
//!
//! Qualcomm EPSS frequency control and CPUCP L3 votes.
//!
//! ## Layers
//!
//! [`table`] decodes firmware operating points. [`Controller`] manages
//! one CPU domain and [`L3`] owns the nine Holi L3 vote slots. Both use
//! the same register and rate vocabulary.
//!
//! ## Who owns what
//!
//! The platform supplies clock rates, domain geometry, optional PDMEM
//! and SDPM windows, CPU hotplug and boost policy. Firmware manages
//! the actual rails and PLLs. The driver owns only the performance votes.
//!
//! ## Concurrency contract
//!
//! Serialize changes per domain. Route a level interrupt to
//! [`IrqHandle::take_irq`] and leave the line masked in the interrupt
//! controller until [`Controller::poll_limit`] reports recovery. Sample
//! counters at least once per hardware wrap.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `with_support` | qcom_cpu_resources_init |
//! | handoff | `start` | qcom_cpufreq_hw_read_lut, qcom_cpucp_l3_probe |
//! | change | `set`, `vote` | qcom_cpufreq_hw_target_index, qcom_icc_l3_cpu_set |
//! | limit | `on_irq`, `poll_limit` | dcvsh_handle_isr, limits_dcvsh_poll |
//! | stop | `stop` | cpufreq policy exit, qcom_cpucp_l3_remove |
//!
//! ## Wiring it into a kernel
//!
//! Provide one domain window per cluster and the full CPUCP window
//! for L3. The latter overlaps the former, but uses disjoint registers.
//! Wrap each provider with a [`clock::Manager`] to aggregate multiple
//! consumers. Quiesce the IRQ before shutdown.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod l3;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod table;
pub use ctrl::{Config, Controller, Irq, IrqHandle, Limit, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use l3::{L3, Target};
pub use table::{Inputs, Point, Table};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-epss";
