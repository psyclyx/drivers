//! # halos-video
//!
//! Shared session types and bounded frame ownership for stateful codecs.
//!
//! ## Layers
//!
//! [`format`] describes a codec direction, coded dimensions, crop and rate.
//! [`arena`] verifies 32-bit IOVA windows. [`queue`] owns staging, device
//! access, completed frames and retained reference pictures.
//!
//! ## Who owns what
//!
//! Each [`Session`] exposes a restricted [`Client`] for its input and
//! output [`Queue`]s. The queues own their DMA buffers. The codec driver
//! alone publishes and completes jobs or retires hardware references.
//! The client chooses byte ranges and application tags.
//! [`Protected`] queues accept device-only leases without CPU access.
//! [`Allocation`] permits both domains in one session table. Staging and
//! readback check each mapping before access.
//!
//! ## Concurrency contract
//!
//! Serialize a session's client and firmware operations. Deliver firmware
//! replies in hardware order. A completed frame may remain a read-only
//! reference after the client releases it. Reuse requires both releases.
//!
//! ## Lifecycle
//!
//! | Transition | Owner | API |
//! | --- | --- | --- |
//! | Reserve and fill | Client | [`Client::reserve`], [`Client::write`] |
//! | Submit | Codec | [`Queue::publish`] |
//! | Deliver | Codec | [`Queue::complete`] |
//! | Consume | Client | [`Client::read`], [`Client::release`] |
//! | Retire reference | Codec | [`Queue::unpin`] |
//! | Revoke after reset | Codec | [`Queue::reset`] |
//!
//! ## Wiring it into a kernel
//!
//! Supply disjoint input and output mappings. Select an alignment that
//! isolates each allocation for cache maintenance. A driver issues the
//! firmware doorbell after publishing all frame and control data. Apply
//! the hardware completion and reference mask before recycling buffers.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic subsystem name.
pub const DEVICE: &str = "video";

pub mod arena;
pub mod format;
pub mod memory;
#[cfg(kani)]
mod proofs;
pub mod queue;

pub use arena::{Arena, Cursor, Span};
pub use format::{Codec, Crop, Direction, Mode, Rate, Size};
pub use memory::{Allocation, Mappable, Memory, Protected};
pub use queue::{Client, Frame, Ownership, Port, Queue, QueueState, Session, Tag, Ticket};

/// Frame queue or geometry failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Invalid dimensions, crop or frame rate.
    Geometry,
    /// Invalid DMA address, alignment or length.
    Buffer,
    /// Overlapping active DMA ranges.
    Overlap,
    /// The selected queue capacity is invalid or exhausted.
    Capacity,
    /// No more lease sequence numbers.
    Exhausted,
    /// Expired or foreign ticket.
    Stale,
    /// The requested ownership transition is not legal.
    Ownership,
}

/// Result of a video operation.
pub type Result<T> = core::result::Result<T, Error>;
