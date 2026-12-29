//! # halos-qcom-wds
//!
//! Qualcomm packet service control over connected QMI endpoints.
//!
//! ## Layers
//!
//! [`Controller`] serializes typed operations on one service. [`Data`]
//! tracks a WDS packet session. [`Quality`] and [`Availability`] track
//! QoS flow changes and DSD radio selection. [`qmi`] defines the wire
//! types and [`ipc::qmi::radio`] owns packet buffers and transactions.
//!
//! ## Who owns what
//!
//! The host discovers each service, configures IPA and MAP, supplies
//! separate packet storage for each client and chooses a subscription,
//! profile and access point. A packet handle belongs to one WDS client.
//! Address application, routing, name resolution and retry policy belong
//! to the network stack. Protocol errors never trigger automatic retry.
//!
//! ## Concurrency contract
//!
//! Serialize operations with notices and peer reset. Bind one client to
//! one connected port. Use separate WDS clients for IPv4 and IPv6. A
//! dropped future leaves the transaction in the controller. Resume it
//! with [`Controller::finish`] on the same port. A side abort has an
//! independent acknowledgement and cannot resolve the original operation.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Bind | [`Controller::configure`] | WDS_BIND_MUX_DATA_PORT, WDS_SET_IP_FAMILY |
//! | Activate | [`Controller::activate`] | WDS_START_NETWORK_INTERFACE |
//! | Configure IP | [`Controller::refresh`] | WDS_GET_RUNTIME_SETTINGS |
//! | Service events | [`Controller::step`] | WDS_PKT_SRVC_STATUS_IND |
//! | Query flow | [`Controller::execute`] | QOS_GET_FLOW_STATUS, DSD_GET_SYSTEM_STATUS |
//! | Disconnect | [`Controller::deactivate`] | WDS_STOP_NETWORK_INTERFACE |
//! | Restart | [`Controller::lost`], [`Controller::rebind`] | QRTR_DEL_SERVER |
//!
//! ## Wiring it into a kernel
//!
//! Pass the QRTR service version and instance to [`Controller::address`].
//! The host provides a connected [`ipc::Packet`] for that service.
//! Submit packets only with a usable [`Data::network`] and the corresponding
//! active MAP link. Keep draining indications even while idle. See
//! libqmi data/qmi-service-{wds,qos,dsd}.json and src/qmicli/qmicli-wds.c.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-wds";
mod config;
mod controller;
mod data;
pub mod error;
mod network;
#[cfg(kani)]
mod proofs;
mod quality;
mod systems;
pub use config::{Binding, Config, Family, Map, Timeouts};
pub use controller::{Command, Controller, Device, Event};
pub use data::Data;
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use ipc::qmi::Step;
pub use network::{Network, V4, V6};
pub use qmi::radio::Reply;
pub use quality::{Flow, Quality};
pub use systems::Availability;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Service peer is present.
    Attached,
    /// Subscription selected.
    Selected,
    /// Data port bound.
    Bound,
    /// Service configured.
    Ready,
    /// Packet handle active, IP parameters needed.
    Linked,
    /// Active packet handle and current IP parameters.
    Online,
    /// Packet forwarding temporarily suspended.
    Suspended,
    /// Service state needs reconciliation.
    Uncertain,
    /// Transport lost.
    Failed,
    /// Host released the session.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Selected => Attached,
        Bound => Configured,
        Ready => Configured,
        Linked => Running,
        Online => Running,
        Suspended => Configured,
        Uncertain => Failed,
        Failed => Failed,
        Stopped => Stopped,
    }
}
