//! Pure IEEE 802.11 channel, element and MPDU codecs.
//!
//! [`channel`] works in MHz with explicitly checked primary positions.
//! [`ie`] walks and writes information elements with extension IDs and
//! fragmentation. [`p2p`] checks Wi-Fi Direct Group Owner negotiation.
//! [`rsn`] validates counted suites without choosing
//! security policy. [`frame`] separates MAC headers and handles clear
//! data conversion, A-MSDUs, beacons and probe responses. [`radiotap`]
//! encodes and parses aligned radio metadata, handles MAC data padding
//! and identifies optional FCS.
//!
//! No channel here implies regulatory permission. The caller supplies
//! allowed channels, authenticated plaintext and negotiated parameters.
#![no_std]
#![forbid(unsafe_code)]
pub mod channel;
pub mod frame;
pub mod ie;
pub mod p2p;
#[cfg(kani)]
mod proofs;
pub mod radiotap;
pub mod rsn;

pub use channel::{Band, Channel, Definition, Width};
pub use ie::{Element, Elements, Id};

/// Wire format failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Too few input bytes.
    Short,
    /// Destination cannot hold the result.
    Space,
    /// Invalid or inconsistent encoding.
    Malformed,
    /// Unsupported frame type, version or representation.
    Unsupported,
}
/// Result of a WLAN codec.
pub type Result<T> = core::result::Result<T, Error>;
