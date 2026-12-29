//! # halos-google-tzprot
//!
//! Trusty media protection service for the Google SoC security processor.
//!
//! ## Layers
//!
//! [`wire`] describes the fixed command and response unions from tzprot-ipc.h.
//! [`Controller`] drives a connected [`ipc::Packet`] using the cancellation and
//! rejection rules of [`gsa::Exchange`].
//!
//! ## Who owns what
//!
//! The host supplies one service connection and holds the media engine and
//! any associated buffers until the service acknowledges the transition.
//! Firmware decides whether a request is allowed.
//!
//! ## Concurrency contract
//!
//! Serialize one controller per service connection. Keep the channel alive
//! across cancelled waits. Only an unsent request may be discarded. On
//! protocol or transport failure, replace the connection and reconcile engine
//! ownership before submitting further work.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Controller::new` | tzprot_probe |
//! | handoff | `Controller::begin` | trusty_protect_ip |
//! | start | `try_send` | tipc_chan_queue_msg |
//! | complete | `try_recv` | tz_srv_handle_msg |
//! | stop | `into_port` | gsa_tz_chan_close |
//! | recover | `finish` | gsa_tz_chan_msg_xchg |
//!
//! ## Wiring it into a kernel
//!
//! Connect the Trusty channel to [`PORT`]. Drive [`Controller::protect`] around
//! secure media use. For services advertising histogram readback, provide the
//! DQE and histogram indices. A nonzero remote status is preserved intact.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller, Timeouts};
pub use gsa::{Error, Fault, Invalid, Phase, Result, Wait};
pub use wire::{Reply, Request};
/// Name of the media protection service.
pub const PORT: &str = "com.android.trusty.media_prot";
/// Diagnostic name.
pub const DEVICE: &str = "google-tzprot";
