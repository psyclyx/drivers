//! Shared firmware formats for Qualcomm's Atheros WLAN controllers.
//!
//! * [`board`] walks aligned `board-2.bin` records and looks up a name.
//! * [`htc`] frames a Copy Engine transfer, checks record boundaries and
//!   encodes the endpoint-zero handshake.
//! * [`wmi`] reads and writes the 24-bit command header and nested TLVs.
//!
//! The driver supplies the ID search order, service routes, credit policy
//! and version-specific message schemas. These codecs have no device state.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod board;
pub mod htc;
pub mod wmi;

#[cfg(kani)]
mod proofs;
