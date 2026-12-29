//! # halos-chre
//!
//! Android Context Hub Runtime host protocol over an ordered packet service.
//! AOSP: platform/shared/idl/host_messages.fbs, host/common,
//! core/host_comms_manager.cc and host/hal_generic/common.
//!
//! ## Layers
//!
//! [`wire`] encodes the CHRE union and decodes typed tables. [`logs`]
//! walks packed diagnostic records. [`image`] handles application headers
//! and fragment cursors. [`Controller`] owns correlation, retry and delivery.
//!
//! ## Who owns what
//!
//! The caller opens the transport, assigns client and endpoint identifiers,
//! authorizes firmware, supplies storage and enforces endpoint permissions.
//! The driver keeps one encoded transaction, one inbound packet and a
//! caller-sized duplicate cache. No application image is included.
//!
//! ## Concurrency contract
//!
//! Serialize access and avoid reentry from callbacks. Notices borrow the
//! receive packet until the callback returns. The callback gives a delivery
//! code for reliable traffic. Persist the controller across dropped futures.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | prepare host client |
//! | Start | [`Controller::start`] | establish connection |
//! | Request | [`Controller::begin`] | submit host message |
//! | Dispatch | [`Controller::advance`] | host protocol decode |
//! | Reply | [`Controller::complete`] | handle correlated response |
//! | Stop | [`Controller::stop`] | disconnect client |
//! | Reset | [`Controller::after_reset`] | hub restart |
//!
//! ## Wiring it into a kernel
//!
//! Bind a packet port carrying one complete CHRE MessageContainer per
//! datagram. Query hub capabilities and enumerate applications before
//! sending data. Service asynchronous messages and pending acknowledgements
//! when idle. Use [`Controller::load`] for a caller-approved application.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "chre";
mod ctrl;
mod delivery;
pub mod error;
mod exchange;
pub mod image;
pub mod logs;
#[cfg(kani)]
mod proofs;
pub mod session;
pub mod wire;
pub use binary32::Binary32;
pub use ctrl::{ACK_BYTES, Binding, Buffers, Controller, Notice, State, Step};
pub use delivery::Receipt;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use exchange::{Capabilities, Config, Key, Retries, Timeouts};
pub use wire::{Code, Envelope, Message, Tag};
