//! The advanced transmit and receive descriptors igb and igc share, as pure
//! byte codecs (82576EB datasheet §7.1.5-7.1.6 and §7.2.3; Linux
//! `e1000_82575.h` `union e1000_adv_tx_desc`,
//! `struct e1000_adv_tx_context_desc`, `union e1000_adv_rx_desc`;
//! `igc_base.h` `union igc_adv_tx_desc`, `union igc_adv_rx_desc`).
//!
//! One layout serves both families: where the I225 gave a field a new use
//! (igb's `seqnum_seed` is the I225's launch time, the reserved bit 7 of
//! `mss_l4len_idx` its Qbv "first" flag, bits 17:16 of `cmd_type_len` its
//! timestamp register, bit 5 of `olinfo_status` its second timer) the
//! codec carries both names and a driver sets only its own.
//!
//! Everything is a function from fields to bytes or bytes to fields,
//! little-endian, with no reference to a ring or a register: the device
//! models decode what the drivers encode with the same code.

pub mod rx;
pub mod tx;

pub use rx::{
    RssType, RxChecksum, RxReadDesc, RxStatErr, RxWriteback, rx_checksum_verdict, rx_read_desc,
};
pub use tx::{L4Type, TxCmd, TxContext, TxData, TxDescKind, tx_desc_done, tx_desc_kind};

/// Size in bytes of every advanced descriptor.
pub const DESC_SIZE: usize = 16;
/// `log2(DESC_SIZE)`: the entry shift of a Tx or Rx [`DescRing`](hw::DescRing).
pub const DESC_SHIFT: u8 = 4;

/// Read a little-endian `u16` at `off`.
#[inline(always)]
pub(crate) fn le16(b: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([b[off], b[off + 1]])
}
/// Read a little-endian `u32` at `off`.
#[inline(always)]
pub(crate) fn le32(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}
/// Read a little-endian `u64` at `off`.
#[inline(always)]
pub(crate) fn le64(b: &[u8], off: usize) -> u64 {
    let mut a = [0u8; 8];
    a.copy_from_slice(&b[off..off + 8]);
    u64::from_le_bytes(a)
}
#[inline(always)]
pub(crate) fn put16(b: &mut [u8], off: usize, v: u16) {
    b[off..off + 2].copy_from_slice(&v.to_le_bytes());
}
#[inline(always)]
pub(crate) fn put32(b: &mut [u8], off: usize, v: u32) {
    b[off..off + 4].copy_from_slice(&v.to_le_bytes());
}
#[inline(always)]
pub(crate) fn put64(b: &mut [u8], off: usize, v: u64) {
    b[off..off + 8].copy_from_slice(&v.to_le_bytes());
}
