//! On-the-wire data: the advanced transmit and receive descriptors and the
//! inline receive timestamp, as pure byte codecs (Linux `igc_base.h`
//! `union igc_adv_tx_desc`, `struct igc_adv_tx_context_desc`,
//! `union igc_adv_rx_desc`; `igc_defines.h` `IGC_ADVTXD_*`, `IGC_RXD_*`,
//! `IGC_RXDEXT_*`; `igc.h` `struct igc_inline_rx_tstamps`).
//!
//! These are the igb advanced descriptors (`pure_igb::wire`) with the I225
//! changes: the context descriptor's second dword is the launch time and
//! bit 7 of `mss_l4len_idx` marks the first frame of a Qbv cycle, the data
//! descriptor selects one of four timestamp registers and the second
//! timer, the receive status reports frame-preemption `SMD` types, and a
//! timestamp can arrive inline at the head of the packet buffer (`TSIP`).
//! The codecs are duplicated rather than shared: driver crates depend on
//! `pure-hw` alone, and the field meanings diverge where it matters.
//!
//! Everything here is a function from fields to bytes or bytes to fields,
//! little-endian, with no reference to a ring or a register. The device
//! model decodes what the driver encodes with the same code, and the proofs
//! in `proofs.rs` exhaust the bounded inputs.

pub mod rx;
pub mod tx;

pub use rx::{RxReadDesc, RxStatErr, RxTimestamps, RxWriteback};
pub use tx::{TxCmd, TxContext, TxData, TxDescKind, tx_desc_kind};

/// Size in bytes of every descriptor (advanced Tx data, Tx context,
/// advanced Rx).
pub const DESC_SIZE: usize = 16;
/// `log2(DESC_SIZE)`: the entry shift of a Tx or Rx [`DescRing`](pure_hw::DescRing).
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
