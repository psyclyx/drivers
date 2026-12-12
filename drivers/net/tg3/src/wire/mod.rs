//! On-the-wire data of the Tigon3, usable without the driver: the send
//! BD and its offload encodings ([`tx`]), the receive BD in its producer
//! and return forms ([`rx`]), the host status block ([`status`]), the
//! statistics registers and their 64-bit totals ([`stats`]), and the
//! NVRAM part decoders and image layout ([`nvram`]), 1000BASE-X autonegotiation ([`serdes`]),
//! the CPU firmware image ([`fw`]) and the external PHYs' phylib decisions ([`phylib`]).

pub mod fw;
pub mod nvram;
pub mod phylib;
pub mod rx;
pub mod serdes;
pub mod stats;
pub mod status;
pub mod tx;

pub use rx::{RetBd, RxVerdict};
pub use status::Status;
pub use tx::{TxBd, TxCaps, TxOffload, TxOpts};

/// The little-endian dword at `at` (callers stay in bounds of their fixed-size array).
#[inline(always)]
pub(crate) const fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// The little-endian word at `at`.
#[inline(always)]
pub(crate) const fn le16(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}
