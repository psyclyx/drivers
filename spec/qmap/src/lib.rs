//! Qualcomm multiplexing and aggregation protocol over raw network packets.
//!
//! [`Mode`] describes the negotiated framing direction. It parses one
//! [`Frame`] or a sequence without borrowing a DMA slice. [`Envelope`]
//! validates output sizes before returning payload space in caller memory.
//! [`coal`] describes downlink coalescing, [`control`] basic commands and
//! markers, and [`dfc`] the in-band bearer grant protocol.
//!
//! linux: include/linux/if_rmnet.h, rmnet_map.h, rmnet_map_data.c,
//! rmnet_descriptor.c, rmnet_map_command.c and dfc_qmap.c.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod checksum;
pub mod coal;
pub mod control;
pub mod dfc;
mod frame;
#[cfg(kani)]
mod proofs;
pub use checksum::{Checksum, Insertion, Trailer};
pub use frame::{Envelope, Frame, Frames, Header, Metadata, Mode, View, padding};
/// Common MAP header size.
pub const HEADER: usize = 4;
/// Wire or buffer failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Incomplete input.
    Short,
    /// Output buffer cannot hold the packet.
    Space,
    /// Invalid frame or payload length.
    Length,
    /// Invalid padding or requested alignment.
    Padding,
    /// Frame format conflicts with the negotiated mode.
    Mode,
    /// Unknown or nested v5 header.
    Extension,
    /// Invalid checksum offsets.
    Checksum,
    /// Coalescing fields or packet count out of range.
    Coalescing,
    /// Segment lengths disagree with the shared header or payload.
    Geometry,
    /// Unsupported command or unexpected command kind.
    Command,
    /// Invalid version, field or reserved value.
    Value,
}
/// Codec result.
pub type Result<T> = core::result::Result<T, Error>;
#[inline]
fn short(b: &[u8], i: usize) -> u16 {
    u16::from_be_bytes([b[i], b[i + 1]])
}
#[inline]
fn word(b: &[u8], i: usize) -> u32 {
    u32::from_be_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]])
}
#[inline]
fn put(b: &mut [u8], i: usize, n: u32) {
    b[i..i + 4].copy_from_slice(&n.to_be_bytes());
}
