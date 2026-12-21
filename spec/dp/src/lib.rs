//! DisplayPort SST over an 8b/10b link.
//!
//! The link and PHY share [`Rate`], [`Lanes`], [`Link`] and [`Drive`].
//! [`Sink`] interprets receiver capabilities and [`Status`] decodes lane
//! status and adjustment requests. [`aux`] validates individual AUX
//! messages. [`alt`] handles DisplayPort VDOs on a Type-C connector.
//! The caller owns all transport, timing, training loops and policy.
//!
//! linux: `include/drm/display/drm_dp.h` and
//! `drivers/gpu/drm/display/drm_dp_helper.c`.
#![no_std]
#![forbid(unsafe_code)]

pub mod alt;
pub mod aux;
pub mod dpcd;
pub mod hdcp;
pub mod link;
#[cfg(kani)]
mod proofs;
pub mod training;

pub use link::{Lanes, Link, Rate, Sink};
pub use training::{Drive, Pattern, Status};

/// A malformed or unsupported message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Not enough bytes for the requested structure.
    Short,
    /// Invalid protocol revision.
    Revision(u8),
    /// Unknown bandwidth code.
    Rate(u8),
    /// Invalid physical lane count.
    Lanes(u8),
    /// Unknown AUX command.
    Command(u8),
    /// Address or end of message out of range.
    Address(u32),
    /// Invalid AUX payload length.
    Length(usize),
    /// Invalid AUX reply code.
    Reply(u8),
}
/// Result of decoding a wire value.
pub type Result<T> = core::result::Result<T, Error>;
