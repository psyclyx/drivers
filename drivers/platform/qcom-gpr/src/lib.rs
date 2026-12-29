//! # halos-qcom-gpr
//!
//! Share one Qualcomm GPR packet channel among independent clients.
//! Linux references are audio-kernel `ipc/gpr-lite.c` (`gpr_callback`,
//! `gpr_send_pkt`, `gpr_probe`) and `ipc/audio-pkt.c` (the service of
//! the remaining ports).
//!
//! ## Layers
//!
//! [`gpr`] checks packet framing. [`Controller`] binds disjoint host
//! ports to receive queues. Every temporary [`Port`] implements
//! [`ipc::Packet`]. Clients own commands, tokens, completion matching,
//! module instances and all protocol policy.
//!
//! ## Who owns what
//!
//! The embedding supplies one remote domain, all selectors and queue
//! memory, and a scratch buffer covering the largest incoming packet.
//! Keep the same underlying transport and channel during a live binding.
//!
//! ## Concurrency contract
//!
//! Serialize access to the controller. Lease one endpoint at a time.
//! Poll [`Controller::pump`] from the transport worker or let clients
//! pull one datagram per receive attempt. A full destination queue
//! preserves its next packet in scratch and applies backpressure to the
//! channel. Service the endpoint named by [`Controller::blocked`].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | of_register_gpr_devices |
//! | Bind | [`Controller::start`], [`Controller::port`] | gpr_probe |
//! | Dispatch | [`Controller::pump`], [`Controller::wait`] | gpr_callback |
//! | Submit | [`ipc::Packet::try_send`] | gpr_send_pkt |
//! | Release | [`Controller::stop`] | gpr_remove |
//! | Reset | [`Controller::lost`], [`Controller::start`] | gpr_notifier_service_cb |
//!
//! ## Wiring it into a kernel
//!
//! Open the remote packet channel before starting the router. Drain the
//! queues before a clean stop. GPR has no reset message. The transport
//! reports a DSP restart by its generation or by an error. Then revoke
//! all client state, call [`Controller::lost`] and reopen the channel.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod controller;
mod endpoint;
pub mod error;
#[cfg(kani)]
mod proofs;
pub use controller::{Controller, Port, Remote, State, Step};
pub use endpoint::{AUDIO, Endpoint, Route, Slot, USER};
pub use error::{Error, Fault, Invalid, Result, Wait};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-gpr";
