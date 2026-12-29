//! # halos-qcom-rmtfs
//!
//! Qualcomm remote-storage shared memory and QMI RMTFS v01 server.
//! The transport translates approved modem requests into bounded sector
//! jobs. All storage identifiers and permissions come from the caller.
//!
//! ## Layers
//!
//! [`window`] owns the guarded allocation and assignment scratch.
//! [`storage`] defines authorized objects and sector dispatch.
//! [`Controller`] validates requests from [`qmi::rmtfs`], publishes
//! responses and manages grants through [`scm::memory`].
//!
//! ## Who owns what
//!
//! Provide dedicated physically contiguous memory, a trusted monitor,
//! an authenticated QRTR peer, a volume table and the backing operations.
//! Keep the buffers and controller alive until [`Controller::stop`].
//! Only the payload window is granted. The host owns both guards.
//!
//! ## Concurrency contract
//!
//! Serialize all server operations, storage completions and peer changes.
//! Retain one controller per authorized endpoint. An in-flight operation
//! blocks further submissions. Do not retry an uncertain write. Resolve
//! monitor and storage outcomes through their respective recovery APIs.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | `Buffer::new`, `Controller::new` | msm_sharedmem_probe |
//! | Grant | [`Controller::start`] | setup_shared_ram_perms |
//! | Run | [`Controller::service`] | rmtfs_iovec |
//! | Recover | `resolve`, `complete`, `disconnect` | remote processor restart |
//! | Release | [`Controller::stop`] | qcom_rmtfs_mem_remove |
//!
//! ## Wiring it into a kernel
//!
//! Register [`SERVICE`] with QRTR and lend its [`ipc::Datagram`] socket.
//! Advertise only preapproved logical volumes. Accept requests after VM
//! assignment. Execute one storage job per call or use the explicit
//! `accept`, `begin`, `complete`, `flush` sequence. Deliver a force-sync
//! indication before planned shutdown if required. Quiesce remote DMA
//! before peer removal or handback.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-rmtfs";
#[cfg(kani)]
mod proofs;

mod control;
pub mod error;
pub mod storage;
pub mod window;
pub use control::Controller;
pub use error::{Error, Fault, Invalid, Result, Wait};
use hw::Bound;
use qmi::rmtfs;
pub use storage::{Access, Completion, Job, Operation, Sector, Slot, Storage};
pub use window::{Buffer, Resolution, Sharing, Window};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Unpublished, host-only memory.
    Attached,
    /// Grant submitted or outcome unresolved.
    Sharing,
    /// Accepting one peer's requests.
    Ready,
    /// Serving an authorized sector vector.
    Work,
    /// Awaiting datagram delivery.
    Reply,
    /// Handback submitted or outcome unresolved.
    Returning,
    /// Confirmed host ownership.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Sharing => Handoff,
        Ready => Running,
        Work => Running,
        Reply => Running,
        Returning => Handoff,
        Stopped => Stopped,
    }
}

/// Remote storage v01 on QRTR.
pub const SERVICE: qrtr::Service = qrtr::Service {
    id: rmtfs::SERVICE,
    instance: rmtfs::VERSION as u32,
};

/// Remote session configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Authenticated peer endpoint.
    pub peer: qrtr::Address,
    /// Bound for publishing responses and indications.
    pub reply: Bound,
    /// Require each caller to allocate before I/O and enforce that bound.
    /// The Linux service normally lends the common window to all approved
    /// objects of a single peer.
    pub require_allocation: bool,
}
impl Config {
    /// Common-window behavior. Supply the host's outbound polling budget.
    pub const fn new(peer: qrtr::Address, reply: Bound) -> Self {
        Self {
            peer,
            reply,
            require_allocation: false,
        }
    }
}
/// Published reply and its original request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Delivery {
    /// Original request header.
    pub request: qmi::Header,
    /// Wire result.
    pub response: rmtfs::Response,
    /// True when a byte-exact duplicate of the last request was answered.
    pub replayed: bool,
}
/// Result of a bounded service step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Progress {
    /// No datagram or transfer pending.
    Idle,
    /// Another sector or a sync remains.
    More,
    /// Completed one request.
    Replied(Delivery),
}
