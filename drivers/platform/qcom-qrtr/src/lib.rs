//! Qualcomm IPC router endpoint (QRTR) over an [ipc::Packet] edge.
//!
//! ## Layers
//!
//! [qrtr] describes the wire format. [Endpoint] owns a local socket
//! and its receive queue. [Controller] maintains the service directory,
//! route announcements, and per-destination flow control. [Port] exposes a
//! connected packet channel and [Socket] receives addressed datagrams.
//!
//! ## Who owns what
//!
//! The caller assigns unique local ports, lends RX slots and two link
//! buffers, and chooses the directory and flow capacities. Supply a packet
//! transport such as the IPCRTR RPMsg channel. No network stack required.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qrtr_endpoint_register |
//! | handoff | `begin`, `start` | qrtr_hello_work |
//! | configure | `connect`, `lookup` | ctrl_cmd_new_lookup |
//! | run | `pump`, `port`, `socket` | qrtr_endpoint_post, qrtr_sendmsg, qrtr_recvmsg |
//! | stop | `request_stop`, `stop` | qrtr_port_remove, qrtr_endpoint_unregister |
//! | recover | `after_reset` | ctrl_cmd_bye |
//!
//! ## Concurrency contract
//!
//! One dispatcher per edge. Pump from owner context until idle or until
//! the host's budget expires. Drain the endpoint named by [Event::Full]
//! before more incoming packets can be processed. After a confirmed read,
//! service the edge again to send RESUME_TX. Deliver mailbox interrupts
//! through the transport. Stop clients before resetting the shared edge.
//!
//! ## Wiring it into a kernel
//!
//! Open the transport for one remote processor, then bind a socket for
//! each client or server. Route channel readiness to the edge worker.
//! When a server disappears, withdraw its address before reconnecting
//! pending clients to a newly announced instance.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod endpoint;
pub mod error;
pub mod flow;
pub mod port;
#[cfg(kani)]
mod proofs;
pub use ctrl::{Config, Controller, Event, State, Timeouts};
pub use endpoint::{Endpoint, Slot};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use port::{Port, Socket};
pub use qrtr::{Address, Server, Service};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-qrtr";
