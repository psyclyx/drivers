//! # halos-rmnet
//!
//! Qualcomm MAP physical link, virtual IP interfaces, aggregate and
//! checksum offload, downlink coalescing and bearer flow control.
//!
//! ## Layers
//!
//! [`Controller`] holds the interface, flow and bearer tables.
//! [`Batch`] or [`Gather`] reserves uplink credit until publication. [`Receive`]
//! borrows an aggregate over a stable [`hw::ByteSource`]. [`Client`]
//! uses [`ipc::qmi`] for DPM, WDA and DFC exchanges. [`qmap`] and
//! [`raw_ip`] handle packet formats independently of the transport.
//!
//! ## Who owns what
//!
//! The host owns modem lifetime, endpoint discovery, packet buffers,
//! DMA synchronization and queue selection. Supply caller-sized
//! [`Tables`] and assign logical IDs, MTUs and QoS marks. The modem
//! owns granted transmit credits. The controller owns unsent feedback.
//!
//! ## Concurrency contract
//!
//! Serialize link changes, packet submission and control events.
//! Keep receive storage immutable until all derived views expire.
//! A dropped transmit batch rolls back reservations. Commit it only
//! after publication. Drain [`Controller::feedback`] before processing
//! another grant or publishing more data. Resume a timed-out QMI
//! exchange with [`Client::finish`] on its original port.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Register | [`Request::Ports`] | DPM_OPEN_PORT |
//! | Negotiate | [`Request::Admin`] | WDA_SET_DATA_FORMAT |
//! | Attach | [`Controller::start`], [`Controller::bind`] | rmnet_register_real_device, rmnet_newlink |
//! | Map flows | [`Controller::map`] | qmi_rmnet_add_flow |
//! | Transmit | [`Controller::batch`], [`Controller::gather`] | rmnet_map_tx_aggregate |
//! | Receive | [`Controller::receive`] | rmnet_map_deaggregate, rmnet_frag_ingress_handler |
//! | Control | [`Controller::command`] | dfc_qmap_cmd_handler |
//! | Disconnect | [`Controller::stop`], [`Controller::lost`] | rmnet_dellink, rmnet_unregister_real_device |
//!
//! ## Wiring it into a kernel
//!
//! Bind each QMI service to its own connected packet endpoint.
//! Use [`Format::negotiated`] or trusted negotiated parameters.
//! Connect the data path to MAP-capable receive and transmit queues.
//! A separate modem control channel carries DFC configuration and
//! queries. Pin the endpoints with [`Controller::bind_path`].
//! [`Controller::try_receive`] and [`Controller::try_control`] check
//! those bindings before consuming packets. Grant and end-marker acknowledgements travel on the data
//! path. Recreate the link and clients after a modem restart.
//! Linux references are rmnet_map_data.c, rmnet_descriptor.c,
//! dfc_qmap.c, dfc_qmi.c, qmi_rmnet.c and wda_qmi.c.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "rmnet";
#[cfg(kani)]
mod proofs;

mod client;
mod config;
mod control;
mod controller;
pub mod error;
mod flow;
mod packet;
mod rx;
mod tx;
pub use client::{Client, Completion, Request, Service, Step};
pub use config::{Commands, Config, Control, Direction, Format, Timeouts};
pub use control::{Command, Feedback, Path};
pub use controller::{Bearer, Controller, Flow, Interface, Tables};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use flow::{Binding, Credit, Key, Watch};
pub use rx::{Coalesced, Datagram, Inbound, Integrity, Member, Receive};
pub use tx::{Batch, Checksum, Gather, Route, Split};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Tables attached.
    Attached,
    /// Negotiated link is online.
    Running,
    /// Modem has acknowledged WDA power save.
    Sleeping,
    /// Link was removed or transport failed.
    Failed,
    /// Queues released by the host.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Sleeping => Running,
        Failed => Failed,
        Stopped => Stopped,
    }
}
