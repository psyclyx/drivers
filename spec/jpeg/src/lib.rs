//! # halos-jpeg
//!
//! Baseline sequential 8-bit JPEG. The wire format follows ITU-T T.81,
//! Annexes A, B, C and F. Annex K supplies example tables.
//!
//! ## Layers
//!
//! [`Frame`] describes component and sampling geometry. [`Tables`]
//! holds the quantizers and canonical Huffman tables. [`parse`] and
//! [`Frame::write_header`] handle marker segments. [`encode`] and
//! [`Header::decode`] handle entropy coding of quantized blocks.
//!
//! ## Who owns what
//!
//! The caller provides table storage and byte slices or [`hw::ByteSource`]
//! views. Codecs process one 8×8 block at a time in scan order.
//!
//! ## Lifecycle
//!
//! Parse through the SOS segment, check geometry against the intended
//! destination, then validate or decode the entropy-coded scan. To
//! compress, select a frame and tables before supplying quantized blocks.
//!
//! ## Wiring it into a kernel
//!
//! Lend a CPU-owned stream or [`hw::DmaBytes`] after the completion
//! fence and cache sync. A hardware decoder can consume the tables and
//! start at [`Header::sos`]. Pixel conversion, transforms and DMA
//! ownership belong to the caller.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod frame;
mod markers;
#[cfg(kani)]
mod proofs;
mod scan;
mod tables;

pub use frame::{Block, Component, Frame, Sampling};
pub use markers::{Header, parse};
pub use scan::encode;
pub use tables::{AC, DC, Huffman, QUANT, Tables, ZIGZAG, scaled};

/// Diagnostic name.
pub const DEVICE: &str = "jpeg";

/// Baseline JPEG validation or coding failure.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    /// The input ends inside a segment, marker or scan.
    Incomplete,
    /// Marker order, lengths or payload boundaries are invalid.
    Marker,
    /// A valid JPEG feature is outside the supported subset.
    Unsupported,
    /// Dimensions or component labels are invalid.
    Frame,
    /// A required table is missing, malformed or out of range.
    Table,
    /// Restart marker interval, number or order is invalid.
    Restart,
    /// Entropy data, padding, a coefficient run or code is malformed.
    Scan,
    /// A block or symbol cannot be represented with the selected tables.
    Coefficient,
    /// Output capacity is insufficient.
    Space,
}

/// Result of a baseline JPEG operation.
pub type Result<T> = core::result::Result<T, Error>;
