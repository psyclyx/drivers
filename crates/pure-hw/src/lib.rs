//! # pure-hw
//!
//! The substrate every driver in this workspace is written against.
//!
//! A driver here is a *pure* state machine: it owns plain data and decides
//! what the hardware should be told, but it never touches the hardware,
//! never allocates, never blocks and never takes a lock. Everything that has
//! an effect on the world is reached through a trait the **caller**
//! implements and passes in as a generic parameter:
//!
//! | Effect                       | Trait / type                 |
//! |------------------------------|------------------------------|
//! | Register (MMIO) access       | [`mmio::Mmio`]               |
//! | Device-visible memory (DMA)  | [`dma::DmaBuffer`]           |
//! | Clock, sleeping, barriers    | [`hal::Hal`]                 |
//! | Diagnostics                  | [`hal::Hal::log`]            |
//!
//! Because every trait is a generic parameter and every method is small and
//! `#[inline]`, a release build monomorphises the driver against the caller's
//! implementation and the abstraction has no runtime cost: an MMIO read in
//! the driver *is* the caller's volatile load.
//!
//! ## Concurrency contract
//!
//! Drivers expose state as separate, independently owned values (for example
//! one value per hardware queue) and take `&mut self` on anything that
//! changes state. The caller decides how those values are shared: a spinlock,
//! a per-CPU slot, a single-threaded executor, or nothing at all. No driver
//! in this workspace contains a lock, an atomic, or a thread.
//!
//! ## Waiting
//!
//! Data paths (submitting work, reaping completions) are synchronous and never
//! wait. Control paths (reset, initialisation, link training) are `async fn`
//! whose only source of `Pending` is [`hal::Hal::sleep`]. The caller drives
//! them with whatever executor it has, down to a trivial poll loop that calls
//! a blocking sleep: see [`hal::block_on`].
//!
//! The crate is `no_std`, has no dependencies, and forbids `unsafe`.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod array_mmio;
pub mod bits;
pub mod dma;
pub mod error;
pub mod hal;
pub mod mmio;
pub mod ring;
pub mod wait;

#[cfg(kani)]
mod proofs;

pub use array_mmio::ArrayMmio;
pub use bits::{Bits, Field};
pub use dma::{BusAddr, DmaBuffer};
pub use error::Timeout;
pub use hal::{Fence, Hal, Instant, Level};
pub use mmio::{Mmio, Reg, Window};
pub use ring::{PhaseRing, Ring, Slot};

/// Prelude: the names a driver crate wants in scope everywhere.
pub mod prelude {
    pub use crate::bits::{Bits, Field};
    pub use crate::dma::{BusAddr, DmaBuffer};
    pub use crate::error::Timeout;
    pub use crate::hal::{Fence, Hal, Instant, Level};
    pub use crate::mmio::{Mmio, Reg, Window};
    pub use crate::ring::{PhaseRing, Ring, Slot};
    pub use crate::wait::wait_for;
    pub use crate::{bitfield, log};
    pub use core::time::Duration;
}
