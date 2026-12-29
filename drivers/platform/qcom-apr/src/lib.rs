//! # halos-qcom-apr
//!
//! Share one Qualcomm APR packet channel among independent clients.
//! Linux references are `techpack/audio/ipc/apr.c`, especially
//! `apr_register`, `apr_cb_func`, `apr_send_pkt` and reset dispatch.
//!
//! ## Layers
//!
//! [`apr`] checks packet framing. [`Controller`] binds disjoint
//! application service ports to receive queues. Every temporary [`Port`]
//! implements [`ipc::Packet`]. Clients own command numbers, tokens,
//! completion matching, dynamic DSP handles and all protocol policy.
//!
//! ## Who owns what
//!
//! The embedding supplies one remote domain, all route patterns and queue
//! memory, and a scratch buffer covering the largest incoming packet.
//! Keep the same underlying transport and channel during a live binding.
//! Masked port selectors use all sixteen bits, including session bits.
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
//! | Attach | [`Controller::new`] | apr_register |
//! | Bind | [`Controller::start`], [`Controller::port`] | apr_register |
//! | Dispatch | [`Controller::pump`], [`Controller::wait`] | apr_cb_func |
//! | Submit | [`ipc::Packet::try_send`] | apr_send_pkt |
//! | Release | [`Controller::stop`] | apr_deregister |
//! | Reset | [`Controller::lost`], [`Controller::start`] | apr_reset |
//!
//! ## Wiring it into a kernel
//!
//! Open the remote packet channel before starting the router. Install
//! matching leases in the Q6 clients. Drain queues before a clean stop.
//! On remote reset revoke all client handles, call [`Controller::lost`]
//! and reopen a fresh transport before restarting.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod controller;
mod endpoint;
pub mod error;
#[cfg(kani)]
mod proofs;
pub use controller::{Controller, Port, Remote, State, Step};
pub use endpoint::{AUDIO, Endpoint, Route, Slot, VOICE, voice};
pub use error::{Error, Fault, Invalid, Result, Wait};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-apr";
