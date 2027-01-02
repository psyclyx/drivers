//! The op mode: what Linux's `iwlmvm` (`mvm/`) does on top of the
//! transport, for a station on one of the 8000 family's devices (8260,
//! 8265) with the firmware that Linux runs on them.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`op`] | [`Mvm`](op::Mvm): start, scan, join, keys, power, frames, and what comes in |
//! | [`cmd`] | commands and small notifications (`fw/api/*.h`) |
//! | [`nvm`] | the device's memory: address, antennas, bands, channels (`mvm/nvm.c`, `iwl-nvm-parse.c`) |
//! | [`phy_db`] | the calibration results between the two images (`iwl-phy-db.c`) |
//! | [`scan`] | scan requests (`mvm/scan.c`) |
//! | [`rate`] | rates and the host's rate scaling (`mvm/rs.c`) |
//! | [`tx`] | the command in front of a frame and its answer (`mvm/tx.c`) |
//! | [`rx`] | received frames (`mvm/rx.c`) |
//! | [`reorder`] | the order of frames in a block-ack session (`net/mac80211/rx.c`) |
//!
//! Frames go out as Ethernet or as a management frame's header and body,
//! and come in as 802.11 frames that the device deciphered. Authentication,
//! association and the key exchange are the caller's, as they are
//! mac80211's and the supplicant's in Linux: [`Mvm`](op::Mvm) has a method
//! for each step of theirs that the firmware has to know of.
//!
//! The caller drives one [`Mvm`](op::Mvm) from one task: it waits for the
//! interrupt, calls [`poll`](op::Mvm::poll), and takes the news from the
//! closure it gives. Methods that talk with the firmware take the same
//! closure, for what comes in while they wait.
//!
//! Not here: aggregates from us (`iwl_mvm_sta_tx_agg()`) and their block
//! acks, VHT and channels wider than 20 MHz, access points, P2P, TDLS and
//! monitors, several interfaces, TKIP and WEP, GCMP, power by BIOS tables
//! (SAR, `iwl_mvm_sar_init()`), reduced power for Bluetooth
//! (`iwl_mvm_bt_coex_reduced_txp()`), unscheduled delivery (U-APSD),
//! wake-on-WLAN, the host's thermal throttling (`mvm/tt.c`; the firmware
//! does its own), dumps, and other families' commands.

pub mod cmd;
pub mod nvm;
pub mod op;
pub mod phy_db;
pub mod rate;
pub mod reorder;
pub mod rx;
pub mod scan;
pub mod tx;
