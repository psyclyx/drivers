//! Small FlatBuffers codec for firmware messages.
//!
//! This implements the standard 32-bit layout with little-endian
//! scalar fields, signed vtable displacements and forward references.
//! [`Table`] reads borrowed buffers with bounds checks on each access.
//! [`Builder`] writes backwards in caller-owned space. Build vectors
//! and child tables first, then their parent table and the root header.
//!
//! The codec knows the binary format, not the application schema.
//! The caller selects field slots, wire types, defaults, mandatory
//! fields, maximum traversal depth and protocol semantics.
//!
//! References: FlatBuffers Internals, google/flatbuffers
//! include/flatbuffers/{base,flatbuffer_builder,table,verifier}.h.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod builder;
#[cfg(kani)]
mod proofs;
mod reader;
mod scalar;
pub use builder::{Builder, Field, Offset};
pub use reader::{Table, Tables, Vector};
pub use scalar::Scalar;
/// Maximum standard buffer length, excluding 64-bit offset extensions.
pub const MAX_BYTES: usize = i32::MAX as usize;

/// Wire or storage error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Field or object exceeds the supplied packet.
    Truncated,
    /// Incorrect alignment or invalid inline object width.
    Alignment,
    /// Invalid or unreachable relative offset.
    Offset,
    /// Malformed table or vtable layout.
    Vtable,
    /// Length exceeds the corresponding wire field.
    Length,
    /// Index outside a vector.
    Index,
    /// Required field absent.
    Missing,
    /// Boolean byte outside zero or one.
    Boolean,
    /// Invalid UTF-8 or string terminator.
    Text,
    /// Root identifier mismatch.
    Identifier,
    /// Insufficient build space.
    Capacity,
}

/// Checked codec operation.
pub type Result<T> = core::result::Result<T, Error>;

/// Alignment of a packed inline structure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Align {
    /// Byte.
    One = 1,
    /// 16-bit word.
    Two = 2,
    /// 32-bit word.
    Four = 4,
    /// 64-bit word.
    Eight = 8,
}
/// Options for a root offset, optional file identifier and length prefix.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Frame {
    /// Four-byte file identifier following the root offset.
    pub identifier: Option<[u8; 4]>,
    /// Include a 32-bit length excluding the size prefix itself.
    pub size_prefixed: bool,
}
impl Frame {
    /// Ordinary firmware datagram with no extra framing.
    pub const PLAIN: Self = Self {
        identifier: None,
        size_prefixed: false,
    };
    const fn prefix(self) -> usize {
        if self.size_prefixed { 4 } else { 0 }
    }
    const fn len(self) -> usize {
        self.prefix() + if self.identifier.is_some() { 8 } else { 4 }
    }
}
