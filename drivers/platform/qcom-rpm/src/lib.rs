//! # halos-qcom-rpm
//!
//! Qualcomm Resource Power Manager over the GLINK/RPMSG service channel.
//!
//! ## Layers
//!
//! [`wire`] encodes v0 and v1 requests and parses both reply formats.
//! [`Controller`] owns sequence numbers, a single outstanding request and
//! optional sleep-state coalescing. [`Bus`] binds it to an [`ipc::Packet`]
//! endpoint and implements [`rpm::Rpm`] for clock, regulator and bus votes.
//!
//! ## Who owns what
//!
//! The platform opens the [`CHANNEL`] endpoint and lends the driver a
//! packet buffer and sleep table. Use one dispatcher per endpoint.
//! The caller arbitrates multiple users of a resource and replays its
//! complete state after a firmware restart. [Controller::bind] records
//! the transport boot for split operations. On a lost endpoint, check
//! [Controller::retired] and recover with [Controller::after_reset].
//!
//! ## Concurrency contract
//!
//! Control writes are serialized across all clients. The nonblocking
//! `begin`, `submit` and `poll` operations can run in an event loop.
//! Dropping a future leaves an outstanding transaction intact. Finish
//! it with `complete` before reusing the slot or reset the link.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux drivers/rpmsg/rpm-smd.c |
//! | --- | --- | --- |
//! | attach | `new` | qcom_smd_rpm_probe |
//! | handoff | `Version::from_tag` | rpm_msg_fmt_ver |
//! | configure | `start` | rpm_channel |
//! | run | `write`, `poll` | msm_rpm_send_data, qcom_smd_rpm_callback |
//! | sleep | `flush`, `try_flush` | msm_rpm_flush_requests |
//! | stop | `stop` | quiesce requests |
//! | recover | `after_reset` | discard the old epoch |
//!
//! ## Wiring it into a kernel
//!
//! Open a GLINK port over RPM message RAM, choose the format using
//! the firmware tag if present, and pass the port to `bus`. Flush
//! deferred votes before sleep. With interrupts masked, call
//! `try_flush` with a bounded budget and abort sleep on backpressure.
//! The [rpm::sleep::Votes] view on [Bus] shares the same pending slot.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Bus, Config, Controller, SleepSlot, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Ack, Rejection, Version};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-rpm";
/// GLINK/RPMSG service name.
pub const CHANNEL: &[u8] = b"rpm_requests";
