//! # halos-libie
//!
//! The admin queue protocol Intel's 40G and E800 Ethernet controllers share
//! (Linux `include/linux/net/intel/libie/adminq.h`, and the control queue
//! code `i40e_adminq.c` and `ice_controlq.c` each carry a copy of),
//! written once. A *family* crate: `no_std`, no `unsafe`, no allocation,
//! depends on `hw` only, and only i40e and ice depend on it.
//!
//! ## Modules, one per concern
//!
//! | Module | Contents | Linux |
//! |--------|----------|-------|
//! | [`desc`] | [`Desc`]: the 32-byte descriptor, [`AqFlags`], [`AqRc`] | `struct libie_aq_desc`, `LIBIE_AQ_FLAG_*`, `enum libie_aq_err` |
//! | [`opc`] | the generic opcodes | `enum libie_adminq_opc` |
//! | [`cq`] | [`ControlQueue<D, V>`](cq::ControlQueue): send/receive rings over caller memory and a [`CqRegs`](cq::CqRegs) value; sync `submit`/`poll`/`receive`, the `async` `command` wrapper | `i40e_adminq.c`, `ice_controlq.c` |
//! | [`caps`] | capability records | `struct libie_aqc_list_caps_elem`, `LIBIE_AQC_CAPS_*` |
//! | [`res`] | Request/Release Resource and the grant | `struct libie_aqc_req_res`, `ice_aq_req_res()` |
//! | [`ctx`] | packed queue-context bit strings | `i40e_write_*()`/`i40e_context_ele`, `pack_fields()`/`ICE_CTX_STORE` |
//!
//! What each device does with the queue (its opcodes, command layouts, the
//! capabilities it keeps, its context tables, its bring-up) stays in its
//! driver.
//!
//! ## Errors: the driver's own
//!
//! The queue runs inside a driver's control path, so its errors are the
//! driver's: [`ControlQueue<D, V>`](cq::ControlQueue) is generic over the
//! driver's `errors!` vocabulary `V` and returns `hw::Error<V>`. The
//! vocabulary qualifies ([`Vocab`]) when its `Wait`, `Invalid` and `Fault`
//! take [`Wait`], [`Invalid`] and [`Fault`] by `From`; see [`error`].
//!
//! ## Verification
//!
//! Pure functions carry proptests beside them and Kani harnesses in
//! `proofs.rs` (`scripts/kani.sh -p libie`); the queue has unit tests here
//! and runs in the i40e and ice scenario tests, fence/sync audits and
//! surprise-removal sweeps against their device models. See README.md.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

/// The device name a `log!` or wait label from this crate carries when it
/// is used on its own ([`error::Standalone`]); in a driver its labels are
/// the driver's.
pub const DEVICE: &str = "libie";

pub mod caps;
pub mod cq;
pub mod ctx;
pub mod desc;
pub mod error;
pub mod opc;
pub mod res;

#[cfg(kani)]
mod proofs;

pub use desc::{AqFlags, AqRc, Desc};
pub use error::{Fault, Invalid, Vocab, Wait};
