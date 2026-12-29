//! # halos-realtek
//!
//! Register-level logic shared by Realtek's rtw88 and rtw89 PCIe Wi-Fi
//! transports (`drivers/net/wireless/realtek/{rtw88,rtw89}`): what Linux
//! writes twice with the same register format and the same expressions,
//! once. A *family* crate (ARCHITECTURE.md, "Layers of the workspace"):
//! it depends on nothing, and only those two drivers (and their models)
//! depend on it. Realtek's Ethernet (`r8169`) is a different family and
//! shares nothing here.
//!
//! ## Modules, one per concern
//!
//! | Module | Contents | Used by |
//! |--------|----------|---------|
//! | [`ring`] | the buffer-descriptor index register (host 11:0, device 27:16) and [`BdIndex`](ring::BdIndex): a ring's `wp`/`rp` arithmetic, one descriptor reserved on TX, both RX `eq_is_full` conventions (Kani) | rtw88, rtw89 |
//!
//! What the two generations do *not* share stays in each driver: the
//! buffer-descriptor layouts (rtw88's two-entry TX BD, rtw89's address
//! info and WD pages), the power-sequence forms (rtw88's cut-masked byte
//! table with the `PFM_WOWL` retry; rtw89's `Op` programs with conditions
//! over e-fuse facts), the H2C/C2H formats and mailboxes, the e-fuse
//! (only rtw88 parses one), and rtw89's FWCMD multi-tag window.
//!
//! ## Verification
//!
//! Proptests beside the code against both drivers' Linux expressions;
//! Kani harnesses in `proofs.rs` (`scripts/kani.sh -p realtek`). The rings
//! built on [`BdIndex`](ring::BdIndex) run in the rtw88 and rtw89 scenario
//! tests, audits and removal sweeps against their models. See README.md.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

/// The device name a `log!` from this crate would carry. It logs nothing.
pub const DEVICE: &str = "realtek";

pub mod ring;

#[cfg(kani)]
mod proofs;
