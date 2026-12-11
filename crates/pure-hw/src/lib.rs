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
//! | I/O port access (x86 `in`/`out`) | [`portio::PortIo`]        |
//! | Device-visible memory (DMA)  | [`dma::DmaBuffer`]           |
//! | Clock, sleeping, barriers    | [`hal::Hal`]                 |
//! | Diagnostics                  | [`hal::Hal::log`]            |
//!
//! Around those, the pure building blocks every driver needs and none
//! should write twice: typed registers and bit fields ([`mmio::Reg`],
//! [`bitfield!`]), verified ring index math and the descriptor ring over
//! a buffer with its doorbell ([`ring`]), bounded waiting
//! ([`wait::wait_for`], [`wait::wait_bit`]), the scatter-list element a
//! caller hands a transfer in as ([`dma::Segment`]), field access into
//! DMA'd spec structures ([`bytes::ByteSource`]), quirk bit sets
//! ([`flags!`](macro@crate::flags)), the PCI id a quirk table is keyed on
//! and the configuration-space view a capability walk needs
//! ([`pci::PciId`], [`pci::PciConfig`], [`pci::Capabilities`]; MSI-X through
//! [`pci::MsixCap`] and [`pci::MsixTable`]), the AMBA PrimeCell id a
//! platform driver's table is keyed on ([`amba::AmbaId`]), a run of
//! I/O ports as an `Mmio` region so one driver serves both the port and
//! memory forms of a device ([`portio::PortWindow`]), and the
//! no-op environment benches and tests measure
//! against ([`hal::NopHal`], [`ArrayMmio`], [`dma::HostDma`]).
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

pub mod amba;
pub mod array_mmio;
pub mod bits;
pub mod bytes;
pub mod dma;
pub mod error;
pub mod flags;
pub mod hal;
pub mod mmio;
pub mod pci;
pub mod portio;
pub mod ring;
pub mod wait;

#[cfg(kani)]
mod proofs;

pub use amba::AmbaId;
pub use array_mmio::ArrayMmio;
pub use bits::{Bits, Field, Register};
pub use bytes::{ByteSource, DmaBytes};
pub use dma::{BusAddr, DmaBuffer, Segment};
pub use error::Timeout;
pub use hal::{Fence, Hal, Instant, Level, NopHal};
pub use mmio::{Mmio, Reg, Window};
pub use pci::{Capabilities, Capability, MsiMsg, MsixCap, MsixTable, PciConfig, PciId};
pub use portio::{PortIo, PortWindow};
pub use ring::{ConstShift, DescRing, DynShift, EntryShift, PhaseRing, Ring, RingError, Slot};
pub use wait::{WaitError, wait_bit, wait_field, wait_for};
