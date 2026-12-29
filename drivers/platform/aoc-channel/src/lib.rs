//! # halos-aoc-channel
//!
//! Numbered host channels over AoC queue services.
//! linux: aoc/aoc_channel_dev.c.
//!
//! ## Layers
//!
//! [`wire`] handles control and data framing. [`Controller`] owns
//! the channel namespace, inboxes and per-queue flow control. [`Port`]
//! exposes one logical channel as an [`ipc::Packet`].
//!
//! ## Who owns what
//!
//! The caller owns the physical AoC queues and lends each endpoint
//! as needed. Use one controller for all six endpoints of an AoC.
//! Each channel has private caller-provided storage for received packets.
//! The host handles service interrupts and wake lock policy.
//!
//! ## Concurrency contract
//!
//! Serialize changes and service calls on each controller. The global
//! channel ID allows wake and non-wake queues to deliver to the same inbox.
//! A port is a short-lived lease of one opening endpoint. Pump its sibling
//! queue separately for asynchronous delivery.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | aocc_probe |
//! | Start | [`Controller::start`] | create_character_device |
//! | Open | [`Controller::open`] | aocc_open |
//! | Dispatch | [`Controller::pump`] | aocc_demux_kthread |
//! | Transfer | [`Port`] | aocc_write and aocc_read |
//! | Close | [`Controller::close`] | aocc_release |
//! | Stop | [`Controller::stop`] | aocc_remove |
//!
//! ## Wiring it into a kernel
//!
//! Open the AoC queues by [`Endpoint::name`]. On each interrupt, pump
//! the corresponding queue. Flush queued flow commands even when there
//! is no new inbound data. Forward shared memory doorbells through
//! [`Controller::doorbell`] and inspect each subscriber's [`Readiness`].
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "aoc-channel";
#[cfg(kani)]
mod proofs;

mod ctrl;
pub mod error;
mod queue;
pub mod wire;
pub use ctrl::{Config, Controller, Port, State, Step, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use queue::{Channel, Flow, Info, Readiness, Slot};
pub use wire::{Control, DOORBELL, Endpoint, Id, Lane, MAX_PACKET, MAX_PAYLOAD, Service};
