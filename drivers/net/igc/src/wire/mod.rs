//! On-the-wire data: the advanced transmit and receive descriptors and the
//! inline receive timestamp, as pure byte codecs (Linux `igc_base.h`
//! `union igc_adv_tx_desc`, `struct igc_adv_tx_context_desc`,
//! `union igc_adv_rx_desc`; `igc_defines.h` `IGC_ADVTXD_*`, `IGC_RXD_*`,
//! `IGC_RXDEXT_*`; `igc.h` `struct igc_inline_rx_tstamps`).
//!
//! The descriptors are igb's advanced descriptors, so their codecs are the
//! family's (`intel_eth::desc`, re-exported here); this module adds what
//! the I225 does differently on receive (completion by length, `RXE`-only
//! drops, `SMD` types, the inline timestamp). Everything is a function
//! from fields to bytes or bytes to fields, little-endian, with no
//! reference to a ring or a register; the model decodes what the driver
//! encodes with the same code.

pub mod rx;
pub mod tx;

pub use intel_eth::desc::{DESC_SHIFT, DESC_SIZE};
pub use rx::{RxReadDesc, RxStatErr, RxTimestamps, RxWriteback};
pub use tx::{TxCmd, TxContext, TxData, TxDescKind, tx_desc_kind};

/// Read a little-endian `u32` at `off`.
#[inline(always)]
pub(crate) fn le32(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}
#[inline(always)]
pub(crate) fn put32(b: &mut [u8], off: usize, v: u32) {
    b[off..off + 4].copy_from_slice(&v.to_le_bytes());
}
