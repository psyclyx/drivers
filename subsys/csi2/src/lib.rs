//! # halos-csi2
//!
//! Shared camera link and packet values for MIPI CSI-2 receivers.
//!
//! ## Layers
//!
//! [`link`] validates physical lane order and computes line rates.
//! [`packet`] represents virtual channels and data types. [`raw`]
//! checks pixel groups and converts packed raw images. [`wire`] processes
//! packet headers and trailers in lane distribution order. [`frame`]
//! tracks packet sequences independently on each virtual channel.
//!
//! ## Who owns what
//!
//! The caller owns the link description and lends slices of samples
//! or image bytes. There are no device handles, effects or allocations.
//!
//! ## Lifecycle
//!
//! Establish lane order and rate, select packet filters, validate word
//! counts, then use the same typed values for PHY and decoder setup.
//!
//! ## Wiring it into a kernel
//!
//! Build [`Lanes`] in sensor transmission order, using zero-based
//! data lane numbers local to the receiver. Pass a [`Link`] to the PHY
//! and a [`PacketId`] to each decoder path. Each hardware block still
//! checks the subset supported by its revision.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "csi2";

pub mod frame;
pub mod link;
pub mod packet;
#[cfg(kani)]
mod proofs;
pub mod raw;
pub mod wire;
pub use link::{Lanes, Link, Phy, Settle};
pub use packet::{DataType, PacketId};
pub use raw::{Bayer, PackingError, Raw};
