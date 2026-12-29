//! # halos-intel-eth
//!
//! Register-level logic shared by Intel's e1000e, igb and igc Ethernet
//! controllers: the protocols and encodings Linux implements three times
//! (`drivers/net/ethernet/intel/{e1000e,igb,igc}`), once. A *family* crate
//! (docs/cohesion-pass-4.md D1): it depends on `hw` and `eth` only, and
//! only those drivers depend on it.
//!
//! ## Modules, one per concern
//!
//! | Module | Contents | Used by |
//! |--------|----------|---------|
//! | [`regs`] | the shared registers (`MDIC`, `EERD`/`EEWR`, `EECD`, `SWSM`, `SW_FW_SYNC`, `RAL`/`RAH`, `MTA`, `VFTA`, `RETA`, `RSSRK`, `MRQC`) and the [`INTEL_ETH`](regs::INTEL_ETH) map | all |
//! | [`mdic`] | [`Mdic`](mdic::Mdic): one clause-22 PHY read or write, with e1000e's offset check, retries and 82579 gap | all |
//! | [`nvm`] | [`Eerd`](nvm::Eerd): `EERD`/`EEWR` word transactions; checksum arithmetic; shared NVM words | all |
//! | [`sem`] | [`Semaphore`](sem::Semaphore): `SWSM` `SMBI`/`SWESMBI`, `SW_FW_SYNC`, the `EECD` grant | all |
//! | [`fc`] | `FlowControl` (`struct e1000_fc_info`), Intel pause advertisement, the NVM pause word, watermarks | all |
//! | [`filters`] | `RAR` words, the multicast hash and table, `VFTA` | all |
//! | [`desc`] | advanced Tx context/data and Rx read/write-back descriptors | igb, igc |
//! | [`itr`] | adaptive interrupt moderation (`*_update_itr`, `*_set_itr`, `*_update_ring_itr`) | igb, igc |
//! | [`rss`] | RSS key, redirection table and `MRQC` encoders | igb, igc (e1000e's 82574) |
//! | [`stats`] | the clear-on-read statistics block's offsets, a clear helper, and the accumulated counters (`HwStats`, read through a family's `reads!` table) | all |
//!
//! Generic IEEE 802.3 pieces (MAC addresses, the Ethernet CRC, pause
//! resolution, MII registers, the Toeplitz hash) are `eth`'s.
//!
//! ## Errors: the driver's own, with no glue
//!
//! A shared protocol runs inside a driver's control path, so its errors are
//! the driver's: the protocol values ([`Mdic<V>`](mdic::Mdic),
//! [`Eerd<V>`](nvm::Eerd), [`Semaphore<V>`](sem::Semaphore)) are generic
//! over the driver's `errors!` vocabulary `V` and return `hw::Error<V>`,
//! which *is* the driver's `Error`, so `?` needs nothing and an
//! `Event::Waited` from an `MDIC` wait in igb reads `igb: wait MdicReady`.
//! The driver's vocabulary qualifies ([`Vocab`]) when its `Wait`, `Invalid`
//! and `Fault` take [`Wait`], [`Invalid`] and [`Fault`] by `From`: give each
//! shared value a same-named variant in the driver's `errors!` blocks and
//! write the three `From` impls (see [`error`]).
//!
//! ```ignore
//! // in the driver's controller, at attach:
//! let mdic = intel_eth::mdic::Mdic::<error::Vocab>::new(phy_addr, t.mdic);
//! let eerd = intel_eth::nvm::Eerd::<error::Vocab>::new(intel_eth::regs::EERD, t.eerd);
//! let mut sem = intel_eth::sem::Semaphore::<error::Vocab>::new(
//!     words, SmbiPolicy::ClearOnce, t.swsm_poll, t.swfw_sync, t.nvm_grant);
//! // in a control path returning the driver's Result:
//! sem.acquire_swfw_sync(hal, &self.regs, swfw::PHY0_SM).await?;
//! let bmsr = mdic.read(hal, &self.regs, 1).await;
//! sem.release_swfw_sync(hal, &self.regs, swfw::PHY0_SM).await;
//! ```
//!
//! Every method takes the narrowest effect bounds: `hal: &H` with
//! `H: Sleep + Diag + ?Sized` (waits) and `regs: &M` with `M: Mmio`; the
//! values hold only their bounds (copied from the driver's `Timeouts` at
//! attach) and are `Copy`.
//!
//! ## Verification
//!
//! Pure functions carry proptests beside them and Kani harnesses in
//! `proofs.rs` (`scripts/kani.sh -p intel-eth`); the protocols run in the
//! igb, igc and e1000e scenario tests against their device models. See
//! README.md.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

/// The device name a `log!` from this crate would carry. It logs nothing:
/// shared protocols report through the driver's labels.
pub const DEVICE: &str = "intel-eth";

pub mod desc;
pub mod error;
pub mod fc;
pub mod filters;
pub mod itr;
pub mod mdic;
pub mod nvm;
pub mod regs;
pub mod rss;
pub mod sem;
pub mod stats;

#[cfg(kani)]
mod proofs;

pub use error::{Fault, Invalid, Vocab, Wait};
