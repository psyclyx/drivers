//! # halos-qcom-dsprm
//!
//! Compute and audio DSP resource control over GLINK, QRTR and SMEM.
//!
//! ## Layers
//!
//! [`Controller`] exchanges resource manager messages with compute DSP
//! firmware. [`Votes`] uses the ADSP low-power QMI service independently.
//! [`stats`] reads the system monitor power feature on any supported DSP.
//!
//! ## Who owns what
//!
//! The host supplies one bound endpoint per service, a [`Resources`]
//! adapter for local votes, an architectural counter in the DSP domain,
//! authorized VTCM tables, and read access to individual SMEM items.
//!
//! ## Concurrency contract
//!
//! Serialize calls per service. A pending command and its acknowledgement
//! survive cancellation. Never send other commands on these endpoints.
//! Service the compute endpoint at the next [`Controller::deadline`] even
//! if no packets arrive.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | cdsp_rm_driver_probe |
//! | Negotiate | [`Controller::start`] | cdsprm_rpmsg_probe |
//! | Dispatch | [`Controller::step`] | cdsprm_rpmsg_callback |
//! | Configure | [`Controller::execute`] | cdsprm_rpmsg_send_details |
//! | Vote | [`Votes::adjust`] | pgs_vote_send_sync_msg |
//! | Observe | [`stats::read`] | sysmon_stats_query_power_residency |
//! | Shutdown | [`Controller::stop`] | cdsprm_rpmsg_remove |
//!
//! ## Wiring it into a kernel
//!
//! Bind [`wire::CHANNEL`] on the compute processor's GLINK edge.
//! The processor sends a version announcement, then the host restores
//! its settings. Keep the dispatcher running to service remote latency
//! and limit requests. Resolve [`qmi::pgs::SERVICE`] separately through
//! QRTR. After a subsystem reset, discard stale traffic and reset each
//! affected client before reconnecting.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-dsprm";
mod control;
pub mod error;
mod power;
#[cfg(kani)]
mod proofs;
pub mod stats;
pub mod wire;
pub use control::{Config, Controller, Event, Profile, Qos, Resources, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use power::{Change, Votes};
pub use wire::{Application, Command, Corner, Partition, Priority, Table, Thermal, Vtcm};
