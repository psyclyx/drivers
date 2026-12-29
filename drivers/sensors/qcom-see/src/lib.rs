//! # halos-qcom-see
//!
//! Qualcomm Snapdragon Sensor Execution Environment client.
//! QSH sns_client_api_v01, sns_client, sns_client_glink, sns_client_ipc
//! and standard sensor schemas. AOSP CHRE platform/slpi/see.
//!
//! ## Layers
//!
//! [`request`] builds typed sensor operations and delivery policy. [`wire`]
//! wraps them for QMI or a direct channel. [`event`] and [`attribute`] decode
//! borrowed reports. [`Controller`] serializes exchanges and tracks streams.
//!
//! ## Who owns what
//!
//! The caller discovers a QMI service or opens an ordered direct channel,
//! provides packet and subscription storage, and chooses data types and
//! units. The controller retains a request across cancellation. Each
//! controller uses one dedicated transport endpoint and firmware client.
//!
//! ## Concurrency contract
//!
//! Serialize access. Keep servicing the port between requests. A callback
//! borrows one event at a time from caller-provided receive storage.
//! Packets arriving before a command reply participate in the same dispatch.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | prepare sensor client |
//! | Connect | [`Controller::start`] | sns_client_init |
//! | Submit | [`Controller::begin`] | sns_client_send |
//! | Dispatch | [`Controller::advance`] | client_ind_cb or client_resp_cb |
//! | Wait | [`Controller::finish`] | sendSeeReqSync |
//! | Drain | [`Controller::shutdown`] | sns_client_deinit |
//! | Reset | [`Controller::after_reset`] | restart after subsystem reset |
//!
//! ## Wiring it into a kernel
//!
//! Use [`wire::service`] for QRTR discovery. Start, resolve sensor IDs with
//! [`Request::lookup`], inspect attributes and request streams. Route reports
//! by sensor ID. Close the transport after shutdown. Discard cached sensor
//! IDs, stale packets and outstanding requests after a firmware restart.
//! [`direct`] separately supports the shared-memory reporting service.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-see";
pub mod attribute;
mod ctrl;
pub mod direct;
pub mod directory;
pub mod error;
pub mod event;
#[cfg(kani)]
mod proofs;
pub mod request;
pub mod wire;

pub use binary32::Binary32;
pub use ctrl::{
    Buffers, Config, Controller, Notice, Operation, Outcome, Slot, State, Step, Ticket, Timeouts,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use event::{Batch, Data, Event};
use protobuf::{Message, Writer};
pub use request::{Command, Effect, Policy, Rate, Request};
pub use wire::{Protocol, Version};

/// Sensor unique identifier, in protocol order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Suid {
    /// Low word.
    pub low: u64,
    /// High word.
    pub high: u64,
}

impl Suid {
    /// Lookup service defined by sns_suid_sensor.
    pub const DIRECTORY: Self = Self {
        low: 0xabab_abab_abab_abab,
        high: 0xabab_abab_abab_abab,
    };
    /// Write sns_std_suid as a nested message.
    pub fn encode(self, w: &mut Writer<'_>, field: u32) -> protobuf::Result<()> {
        w.message(field, |w| {
            w.fixed64(1, self.low)?;
            w.fixed64(2, self.high)
        })
    }
    /// Read sns_std_suid.
    pub fn parse(m: Message<'_>) -> protobuf::Result<Self> {
        Ok(Self {
            low: m.required(1)?.fixed64()?,
            high: m.required(2)?.fixed64()?,
        })
    }
}
