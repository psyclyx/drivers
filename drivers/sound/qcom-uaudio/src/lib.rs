//! # halos-qcom-uaudio
//!
//! Qualcomm ADSP USB audio offload service over QMI and QRTR.
//! Accepts stream requests, lends xHCI resources to a selected peer,
//! maps payload and ring pages, and retires those mappings on release.
//!
//! ## Layers
//!
//! [`wire`] implements the UAUDIO v01 service. [`descriptor`] extracts
//! AudioStreaming altsettings and endpoint descriptors. [`mapping`]
//! lays out the DSP's IOVA window. [`ctrl`] owns stream leases, request
//! correlation, replies, disconnection and cleanup.
//!
//! ## Who owns what
//!
//! The host owns USB audio negotiation, the physical xHCI, protected
//! memory, QRTR endpoint, IOMMU domain and invalidation channel.
//! [`Platform`] bridges those USB resources without transferring the
//! buffers to the service. Reserve the configured IOVA range exclusively
//! for [`Controller`]. Borrow one [`Slot`] per simultaneous stream.
//!
//! ## Concurrency contract
//!
//! Bind one authenticated peer and one secondary interrupter to each
//! controller. Serialize service and removal calls on a work queue. The
//! coprocessor owns the lent rings while a lease is live. Do not queue
//! audio transfers on those endpoints or reuse the mapped pages.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Controller::new` | uaudio_qmi_plat_probe |
//! | handoff | register `SERVICE` | uaudio_qmi_svc_init |
//! | configure | `Descriptors::parse` | prepare_qmi_response |
//! | start | `start` | qmi_add_server |
//! | run | `service` | handle_uaudio_stream_req |
//! | stop | `disconnect`, `shutdown` | uaudio_disconnect_cb, uaudio_dev_release |
//! | recover | isolate peer, then `shutdown` | uaudio_qmi_disconnect_work |
//!
//! ## Wiring it into a kernel
//!
//! Register the v01 service on QRTR. Use its socket as [`ipc::Datagram`].
//! Select the authorized peer externally. Prepare and return leased rings
//! through the USB host's isochronous handoff interface. Process one request
//! per service call. Continue servicing until the queue is empty. Send a
//! disconnect before physical removal. Isolate the remote DMA master
//! before forced reclamation after peer loss or interrupted cleanup.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-uaudio";
pub mod ctrl;
pub mod descriptor;
pub mod error;
pub mod mapping;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Bus, Config, Controller, Outcome, Platform, Slot, State, Timeouts};
pub use descriptor::{Descriptors, Endpoint};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use mapping::{Backing, Resources, Window};
pub use usb::wire::ch9::Speed;
pub use wire::{Direction, Format, Reject, Request, SERVICE, Token};
