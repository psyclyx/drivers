//! Qualcomm SMEM mailbox. The modem lays out up to four client channels in
//! one shared-memory item. Each has a ring per direction that carries
//! timestamped records. An SMP2P bit per client says that a record is urgent.
//! On the SM8850 the WLAN driver uses client zero to tell the modem which
//! channel it is on.
//!
//! ## Layers
//!
//! [`wire`] holds the client map and record headers, [`ring`] the index
//! arithmetic. [`Mailbox`] moves records.
//!
//! ## Who owns what
//!
//! The modem allocates the item and writes the map. This side writes one
//! index per ring and the bytes it sends. The caller owns SMEM and the SMP2P
//! entry `smem-mailbox`.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Mailbox::attach`] | read_client_info_map |
//! | Open | [`Mailbox::open`] | smem_mailbox_start |
//! | Run | [`Mailbox::write`], [`Mailbox::read`], [`Mailbox::ring`] | smem_mailbox_write, smem_mailbox_read |
//! | Close | [`Mailbox::close`] | smem_mailbox_stop |
//!
//! ## Concurrency contract
//!
//! One owner calls every method. The modem uses its own ends of both rings at
//! any time.
//!
//! ## Wiring it into a kernel
//!
//! Try [`Mailbox::attach`] when the modem is up and again on the next use
//! while it returns `None`. Pass SMP2P edges to [`Mailbox::woken`] and read
//! the clients it names. After a modem restart attach again.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod ctrl;
mod error;
#[cfg(kani)]
mod proofs;
pub mod ring;
pub mod wire;
pub use ctrl::{Mailbox, Message};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
/// Diagnostic source.
pub const DEVICE: &str = "qcom-smem-mailbox";
