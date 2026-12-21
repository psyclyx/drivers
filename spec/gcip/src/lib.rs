//! Google Common IP accelerator firmware interfaces.
//!
//! [image] reads authenticated metadata as untrusted input. Its
//! configuration produces a checked mapping plan, independent of
//! page allocation, protection or IOMMU programming. [ring] handles
//! the two non-power-of-two queue encodings. Every number on the
//! firmware interface uses little-endian byte order.
//!
//! The host owns all input and output storage. The transport must
//! retain a mapping until the corresponding reply or a processor
//! reset that also quiesces DMA. Firmware authentication, cache
//! synchronization, ordering, deadlines and doorbells live outside
//! this crate.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod extra;
pub mod image;
pub mod kci;
#[cfg(kani)]
mod proofs;
pub mod ring;
pub mod telemetry;
pub mod uci;
pub mod usage;
pub mod vii;

/// Diagnostic name.
pub const DEVICE: &str = "gcip";

/// Firmware interface error.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    /// Missing or extra packet bytes, truncated image or incomplete record.
    Length,
    /// Header magic, generation or target mismatch.
    Header,
    /// Invalid field or unknown discriminator.
    Value,
    /// Unsupported or contradictory permissions.
    Privilege,
    /// Physical or virtual extent crosses an address boundary.
    Address,
    /// Invalid granularity or encoded alignment.
    Alignment,
    /// Unsupported size encoding.
    Size,
    /// Conflicting regions in the same address space.
    Overlap,
    /// Invalid queue size, pointer or producer-consumer ordering.
    Ring,
    /// Insufficient output storage.
    Space,
}
/// Result of a checked conversion.
pub type Result<T> = core::result::Result<T, Error>;
