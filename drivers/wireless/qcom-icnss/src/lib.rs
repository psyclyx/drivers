//! # halos-qcom-icnss
//!
//! Integrated Qualcomm WLAN subsystem control. Supports the WLFW and DMS
//! v01 startup path, firmware power and calibration requests, host-owned
//! mappings and copy engine setup.
//!
//! ## Layers
//!
//! [`ctrl`] owns lifecycle and power policy. [`power`] sequences supply,
//! reference clock and shared memory grants. [`event`] keeps asynchronous
//! firmware notices. [`provision`] implements addressed files and the
//! provisioned MAC handoff. [`qmi::wlfw`] and [`qmi::dms`] define the
//! wire formats. The private protocol layer uses [`ipc::Datagram`].
//!
//! ## Who owns what
//!
//! The kernel owns QRTR service discovery, authentication, reset and
//! the reserved shared memory. The driver retains validated permission
//! grants until [`Controller::after_reset`]. The packet transport and
//! DMA engine driver have distinct lifetimes. Keep shared memory pinned
//! while firmware owns it, including across WLAN mode changes.
//!
//! ## Concurrency contract
//!
//! Serialize methods on a dedicated local QRTR socket. Run [`Controller::pump`]
//! on receive notifications between calls. Blocking controls service
//! indications internally. A submitted command remains pending after
//! cancellation or timeout. [`Controller::stop`] can supersede it with mode
//! off after the host has quiesced the copy engines. For an interrupted
//! boot or missing peer, isolate the remote subsystem and call
//! [`Controller::after_reset`]. External resource changes must be bounded
//! and idempotent. Explicit refusal preserves the previous vote. After
//! cancellation, recover providers before reconciling outstanding votes
//! with `stop` or `after_reset`. [`power::Grants`] records completed
//! ownership transfers and [`power::Supply`] stores regulator requests.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Controller::new` | icnss_probe |
//! | handoff | `start` | icnss_driver_event_server_arrive |
//! | reset | `wait_msa`, `board`, `calibration` | ath10k_qmi_event_msa_ready |
//! | configure | `wait_ready`, `provision` | icnss_driver_event_fw_ready_ind |
//! | start | `enable` | icnss_send_wlan_enable_to_fw |
//! | run | `pump`, `wake`, `battery` | WLFW indication and power handlers |
//! | stop | `stop` | ath10k_snoc_hif_power_down |
//! | recover | `restart_ack`, `removed`, `after_reset` | icnss_pd_restart_complete |
//!
//! ## Wiring it into a kernel
//!
//! Discover [`WLFW`] and optionally [`DMS`] on QRTR. Pass the trusted
//! service records and firmware resource callbacks. If the host supplies
//! board data, wait for shared memory readiness and select files by
//! [`Identity`]. Feed any queued calibration transfers while waiting for
//! firmware. Provision a MAC after readiness. Obtain the target CE routing
//! from the WLAN transport and call [`Controller::enable`] before preparing
//! host DMA. Quiesce the transport before sleep, mode off or reset.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-icnss";
pub mod ctrl;
pub mod error;
pub mod event;
pub mod irq;
pub mod policy;
pub mod power;
#[cfg(kani)]
mod proofs;
mod protocol;
pub mod provision;
mod runtime;
pub use ctrl::{Boot, Config, Controller, Profile, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use event::{CalibrationRequest, Identity, Notice, Notifications, Restart};
pub use irq::{Crash, Irq, IrqHandle};
pub use policy::{Band, Battery, Hang, Msa, Permissions, Thresholds};
pub use power::{Plan, Rail, Resource, Vote};
pub use provision::{Board, Mac};
use qmi::wlfw;
use qrtr::{Address, Server, Service};

/// Integrated firmware service selector.
pub const WLFW: Service = Service {
    id: wlfw::SERVICE,
    instance: (wlfw::INSTANCE << 8) | wlfw::VERSION as u32,
};
/// Device management service selector.
pub const DMS: Service = Service {
    id: qmi::dms::SERVICE,
    instance: qmi::dms::VERSION as u32,
};
