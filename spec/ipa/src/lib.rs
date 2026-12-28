//! Wire formats for Qualcomm IPA 4.11, with the 5.5 rule headers and packet
//! status in [`rule::v5`] and [`status::v5`]. Commands, pointers, equations,
//! NAT records and counters are the same in both.
//!
//! This crate owns no DMA memory. The caller validates physical or
//! I/O virtual addresses against its mapped regions. Command addresses
//! already include any SRAM reservation offset unless explicitly noted.
//!
//! linux: drivers/net/ipa/ipa_cmd.c, ipa_endpoint.c and the vendor
//! ipahal_i.h, ipahal_fltrt_i.h and ipahal_nat_i.h.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod command;
pub mod context;
pub mod nat;
#[cfg(kani)]
mod proofs;
pub mod rule;
pub mod stats;
pub mod status;
pub use command::{Command, Payload, Table};
/// Wire and buffer validation errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Truncated or oversized record.
    Length,
    /// Field does not fit its hardware width.
    Range,
    /// Invalid or wrapping range.
    Address,
    /// Invalid offset or address alignment.
    Alignment,
    /// Unknown or unsuitable opcode.
    Opcode,
    /// Reserved bits or noncanonical data.
    Reserved,
    /// Incorrect table shape or processing stage.
    Format,
    /// Inconsistent or unsupported rule equation.
    Equation,
    /// Caller-supplied storage exhausted.
    Capacity,
}

/// Outcome of a wire-format operation.
pub type Result<T> = core::result::Result<T, Error>;
/// Sentinel used for a filter or routing rule miss.
pub const MISS: u16 = 0x3ff;
/// Maximum tag value carried by an IPA packet.
pub const MAX_TAG: u64 = (1 << 48) - 1;
/// One IPA IP address family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ip {
    /// IPv4.
    V4,
    /// IPv6.
    V6,
}
/// Check an interval against its containing length.
pub(crate) const fn fits(start: u32, size: u32, limit: u32) -> bool {
    start <= limit && size <= limit - start
}
