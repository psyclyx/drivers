//! # halos-qcom-cpucp
//!
//! Control processors of the Qualcomm SM8850 (Canoe) CPU subsystem. CPUCP
//! runs the memory latency governor and other algorithms, PDP0 the clocks
//! of the CPU clusters. Both speak SCMI over shared memory and a mailbox.
//!
//! ## Layers
//!
//! [`mbox`] has the doorbells of both directions. [`agent`] sends one SCMI
//! command and polls for its reply. [`perf`] is the standard performance
//! protocol, [`vendor`] protocol 0x80 of Qualcomm with its parameters.
//! [`log`] finds and copies the text logs. [`telemetry`] reads the counters
//! of the subsystem, with its sleep statistics. Message formats of the
//! standard are in `halos-scmi`.
//!
//! ## Who owns what
//!
//! | Value | Windows | Context |
//! |---|---|---|
//! | [`Receiver`] | `rx` | control |
//! | [`Irq`] | `rx` | interrupt |
//! | [`Sender`] | `tx` | any |
//! | [`Perf`], [`Vendor`] | request memory, `tx` | control |
//! | [`Inbox`] | event memory | after its channel rang |
//! | [`FastLevel`] | a word at the address from the firmware | scheduler |
//! | [`telemetry::Counters`] | counters in shared memory | any |
//!
//! ## Concurrency contract
//!
//! [`Receiver`] and [`Irq`] use different registers, so the interrupt can
//! come at any time. Each processor has one request channel, and `&mut`
//! keeps it to one command at a time.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Receiver::start`, `enable` | qcom_cpucp_mbox_probe, qcom_cpucp_mbox_startup |
//! | find | `Perf::start`, `domain`, `levels` | scmi_perf_protocol_init |
//! | run | `Perf::set`, `FastLevel::set` | scmi_perf_level_set |
//! | configure | `Vendor::memlat`, `set`, `start` | cpucp_memlat_init, qcom_scmi_set_param |
//! | resume | `Receiver::restore` | - |
//! | detach | `Receiver::stop` | qcom_cpucp_mbox_shutdown |
//!
//! ## Wiring it into a kernel
//!
//! Map `tx`, `rx` and the shared memories uncached. Channels of CPUCP: 0
//! requests, 1 log, 2 events, 7 migration hints. PDP0: 0 requests, 1
//! events, 2 log. PDP1 has its log in channel 3 of the same `rx` window.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-cpucp";
pub mod agent;
pub mod error;
pub mod log;
pub mod mbox;
pub mod perf;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod telemetry;
pub mod vendor;
pub use agent::{Agent, Config, Inbox, Notice, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use mbox::{Irq, Receiver, Rings, Sender};
pub use perf::{Domain, Fast, FastLevel, Perf};
pub use vendor::Vendor;
