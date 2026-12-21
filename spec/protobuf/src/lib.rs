//! Allocation-free Protocol Buffers wire format.
//!
//! [`Decoder`] provides incremental decoding. [`Message`] validates all
//! top-level fields and borrows byte strings, with optional typed access
//! and helpers for repeated numbers. [`Writer`] produces canonical
//! varints, field keys and length prefixes in a caller-provided slice.
//!
//! Field numbers and types belong to the application schema. Use an
//! integer's wire bits for floating point fields. Embedded messages are
//! parsed on demand, so the application controls nesting and work limits.
//! Deprecated groups and schema reflection are outside this codec.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod decode;
mod encode;
#[cfg(kani)]
mod proofs;
pub use decode::{Decoder, Field, Message, Numbers, Value, Values, varint};
pub use encode::{Writer, encode_varint};

/// Maximum encodable field number, including the internally reserved range.
pub const MAX_FIELD: u32 = (1 << 29) - 1;
/// Maximum supported message or field payload length.
pub const MAX_BYTES: usize = i32::MAX as usize;
/// Maximum bytes in a 64-bit varint.
pub const MAX_VARINT: usize = 10;

/// Wire or buffer error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Missing input bytes.
    Truncated,
    /// Numeric value or varint exceeds the intended width.
    Overflow,
    /// Invalid field number.
    Number,
    /// Invalid wire type.
    Wire,
    /// Deprecated group encountered.
    Group,
    /// Known field has the wrong wire type.
    Type,
    /// Message or field exceeds the size limit.
    Length,
    /// Required field absent.
    Missing(u32),
    /// Repeated occurrence of a field requiring uniqueness.
    Duplicate(u32),
    /// Invalid UTF-8.
    Text,
    /// Boolean outside zero or one.
    Boolean,
    /// Insufficient output space.
    Capacity,
}

/// Checked wire operation.
pub type Result<T> = core::result::Result<T, Error>;

/// Numeric element type for a packed or unpacked sequence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Numeric {
    /// Unsigned variable-width value.
    Varint = 0,
    /// Eight-byte little-endian word.
    Fixed64 = 1,
    /// Four-byte little-endian word.
    Fixed32 = 5,
}

/// Map a signed integer to a ZigZag value.
pub const fn zigzag(value: i64) -> u64 {
    (value.cast_unsigned() << 1) ^ (value >> 63).cast_unsigned()
}
/// Decode a ZigZag value, including the most negative integer.
pub const fn unzigzag(value: u64) -> i64 {
    (value >> 1).cast_signed() ^ -(value & 1).cast_signed()
}
/// Length of the minimal encoding of a varint.
pub const fn varint_len(value: u64) -> usize {
    let bits = u64::BITS - value.leading_zeros();
    if bits == 0 {
        1
    } else {
        bits.div_ceil(7) as usize
    }
}
