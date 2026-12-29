//! Raw-IP packet geometry and transport offload for DMA and byte slices.
//!
//! [`Packet::parse`] handles any IP protocol. [`Headers::parse`] additionally
//! checks TCP or UDP boundaries. Use [`Headers::template`] on the common
//! header of a receive aggregate whose length fields describe one segment.
//! [`rewrite`] edits a copied header over separate payload memory. [`segment`]
//! builds a complete packet in caller storage.
//!
//! RFC 791, 768, 1071, 8200 and 9293. linux: rmnet_map_segment_coal_skb
//! and cpif_build_skb_gro.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod checksum;
mod packet;
#[cfg(kani)]
mod proofs;
mod split;
pub use checksum::{Status, Sum, pseudo, verify};
pub use packet::{
    Addresses, Fragment, Headers, Packet, Transport, Version, is_tcp_ack, is_tcp_bare,
};
pub use split::{Checksum, Segment, repair, rewrite, segment};
/// Packet format or buffer error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Unsupported IP version.
    Version,
    /// IP or transport header is truncated.
    Short,
    /// Invalid IP, extension or transport length.
    Length,
    /// Header offset or packet size is not representable.
    Size,
    /// Packet is part of a fragmented datagram.
    Fragment,
    /// Transport protocol other than TCP or UDP.
    Protocol,
    /// Routing, authentication or address options prevent safe checksum calculation.
    Extension,
    /// Output storage is too short.
    Space,
}
/// Packet parsing or assembly result.
pub type Result<T> = core::result::Result<T, Error>;
