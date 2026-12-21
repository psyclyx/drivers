//! Legacy JEDEC replay protected memory block (RPMB) frames shared
//! by eMMC and UFS. Linux `include/linux/rpmb.h`, `mmc_route_rpmb_frames`
//! and `ufs_rpmb_route_frames` give the transfer order.
//!
//! [`Frame`] owns exactly one frame. The caller constructs requests, sets
//! the final write MAC, provides the response storage and keeps its key
//! outside this crate. [`Plan`] validates an entire group before transport.
//! Payload and status remain untrusted after I/O. Use [`Plan::verify`] with
//! an authenticating provider before accepting them. No key programming,
//! cryptographic primitives, device access, retries or allocation.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod frame;
#[cfg(kani)]
mod proofs;
mod route;

pub use frame::{BLOCK, Frame, MAC_BYTES, Mac, Message, Nonce, SIZE};
pub use route::{Geometry, Medium, Phase, Plan, Receipt, Step};

/// Frame or protocol validation failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Empty transfer, unsupported frame count, or wrong transfer direction.
    Length,
    /// Operation or region unavailable. Key programming is never routed.
    Unsupported,
    /// Inconsistent frame type, count, result or address within a batch.
    Header,
    /// The request would address data outside the partition or region.
    Address,
    /// A write would wrap the monotonic counter.
    Exhausted,
    /// The device reported a nonzero result. Error reports may be unauthenticated.
    Device(u16),
    /// The provider rejected the response MAC.
    Authentication,
    /// The response did not echo the request nonce.
    Nonce,
    /// A write acknowledgement did not advance the counter by one.
    Counter,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Length => "invalid RPMB transfer length",
            Self::Unsupported => "unsupported RPMB operation or region",
            Self::Header => "inconsistent RPMB frame header",
            Self::Address => "RPMB access out of range",
            Self::Exhausted => "RPMB write counter exhausted",
            Self::Device(status) => return write!(f, "RPMB result {status:#06x}"),
            Self::Authentication => "RPMB MAC rejected",
            Self::Nonce => "RPMB nonce mismatch",
            Self::Counter => "RPMB counter mismatch",
        })
    }
}
impl core::error::Error for Error {}
