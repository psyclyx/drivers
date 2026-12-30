//! # halos-ath12k
//!
//! The data path formats of Qualcomm's Wi-Fi 7 client chips, as Linux's
//! `drivers/net/wireless/ath/ath12k` has them for QCC2072 and Qualcomm's own
//! driver for Peach (WCN786x). Host and chip exchange frames through rings in
//! memory: the host queues them for the transmit classifier (TCL), the buffer
//! manager (WBM) returns them, and the reorder engine (REO) hands over what
//! came, in order.
//!
//! | Module | Contents | Linux |
//! |--------|----------|-------|
//! | [`desc`] | entries of the rings: buffer addresses, [`desc::TclDataCmd`], [`desc::TxCompletion`], [`desc::ReoDest`], [`desc::WbmRelease`] | `wifi7/hal_desc.h`, `wifi7/hal_tx.c`, `wifi7/hal_rx.c` |
//! | [`rx`] | what the chip writes before a received frame ([`rx::MsduEnd`], [`rx::MpduStart`]) | `wifi7/hal_qcc2072.c`, `wifi7/hal_rx_desc.h` |
//! | [`reo`] | reorder queues and the commands that change them | `wifi7/hal_rx.c`, `wifi7/dp_rx.c` |
//! | [`htt`] | ring setup and filter messages to the firmware, peer map events | `wifi7/dp_rx.c`, `dp_htt.c` |
//! | [`wmi`] | the words that this firmware expects after those of `ath10k`'s commands | `wmi.c` |
//!
//! The transport below (PCIe, MHI, Copy Engine, HTC, QMI boot) is
//! `halos-ath11k`, which has these chips as rows. All of this crate is pure:
//! it holds no rings, touches no register and never waits.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod desc;
pub mod htt;
pub mod reo;
pub mod rx;
pub mod wmi;

#[cfg(kani)]
mod proofs;

/// `len` bits of `v` from bit `at` (`le32_get_bits()`).
const fn bits(v: u32, at: u32, len: u32) -> u32 {
    v >> at & ((1 << len) - 1)
}
const fn bit(v: u32, at: u32) -> bool {
    v >> at & 1 != 0
}
