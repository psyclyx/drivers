//! On-the-wire data: the 16-byte Tx and Rx descriptors and the tally
//! counter block, as pure byte codecs (Linux `r8169_main.c`: `struct
//! TxDesc`, `struct RxDesc`, `enum rtl_desc_bit`, `enum rtl_tx_desc_bit*`,
//! `enum rtl_rx_desc_bit`, `struct rtl8169_counters`).
//!
//! Everything here is a function from fields to bytes or bytes to fields,
//! little-endian, with no reference to a ring or a register. The device
//! model decodes what the driver encodes and vice versa with the same code,
//! and the proofs in `proofs.rs` exhaust the bounded inputs.
//!
//! Both descriptors are `opts1, opts2, addr` (two little-endian dwords and a
//! qword). The first dword's top bits are the ring protocol
//! ([`desc::OWN`], [`desc::EOR`], [`desc::FS`], [`desc::LS`]); the rest of
//! `opts1` is the length plus per-direction flags.

pub mod counters;
pub mod rx;
pub mod tx;

pub use counters::Counters;
pub use rx::{RxChecksum, RxDesc, RxStatus, RxVerdict};
pub use tx::{TxDesc, TxOffload, TxOpts};

/// Size in bytes of a Tx or Rx descriptor.
pub const DESC_SIZE: usize = 16;
/// `log2(DESC_SIZE)`: the entry shift of the Tx [`DescRing`](pure_hw::DescRing).
pub const DESC_SHIFT: u8 = 4;
/// `NUM_TX_DESC`: Linux's (fixed) Tx ring size.
pub const NUM_TX_DESC: u32 = 256;
/// `NUM_RX_DESC`: Linux's (fixed) Rx ring size.
pub const NUM_RX_DESC: u32 = 256;
/// `R8169_RX_BUF_SIZE`: `SZ_16K - 1`, the buffer length every Rx descriptor
/// advertises (and the largest the length field holds).
pub const RX_BUF_SIZE: u32 = (16 << 10) - 1;
/// Descriptor rings must be 256-byte aligned ("Rx and Tx descriptors needs
/// 256 bytes alignment", `rtl_open()`).
pub const RING_ALIGN: u64 = 256;

/// `enum rtl_desc_bit`: the first dword's ring protocol bits, shared by Tx
/// and Rx descriptors.
pub mod desc {
    /// `DescOwn`: descriptor is owned by the NIC.
    pub const OWN: u32 = 1 << 31;
    /// `RingEnd`: end of the descriptor ring (the device wraps after this one).
    pub const EOR: u32 = 1 << 30;
    /// `FirstFrag`: first segment of a packet.
    pub const FS: u32 = 1 << 29;
    /// `LastFrag`: final segment of a packet.
    pub const LS: u32 = 1 << 28;
}

/// Byte offset of `opts1` in either descriptor (the dword a poll reads).
pub const OPTS1_OFFSET: usize = 0;
/// Byte offset of `opts2`.
pub const OPTS2_OFFSET: usize = 4;
/// Byte offset of `addr`.
pub const ADDR_OFFSET: usize = 8;

#[inline(always)]
pub(crate) fn le32(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}
#[inline(always)]
pub(crate) fn le64(b: &[u8], off: usize) -> u64 {
    let mut a = [0u8; 8];
    a.copy_from_slice(&b[off..off + 8]);
    u64::from_le_bytes(a)
}
#[inline(always)]
pub(crate) fn put32(b: &mut [u8], off: usize, v: u32) {
    b[off..off + 4].copy_from_slice(&v.to_le_bytes());
}
#[inline(always)]
pub(crate) fn put64(b: &mut [u8], off: usize, v: u64) {
    b[off..off + 8].copy_from_slice(&v.to_le_bytes());
}
