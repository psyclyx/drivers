//! # halos-hw
//!
//! The vocabulary every driver in this workspace is written in.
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
//! | Time                         | [`hal::Clock`]               |
//! | Waiting                      | [`hal::Sleep`]               |
//! | Memory ordering              | [`hal::Barrier`]             |
//! | Logs and structured events   | [`hal::Diag`]                |
//!
//! ([`hal::Hal`] is the last four together.)
//!
//! Around those, the pure building blocks every driver needs and none
//! should write twice:
//!
//! * registers: typed offsets and bit fields ([`mmio::Reg`],
//!   [`bitfield!`]) and the register map tooling reads ([`regs!`]);
//! * memory: verified ring index math and the descriptor ring with its
//!   doorbell ([`ring`]), command tags ([`tags::TagSet`]), scatter-list
//!   elements ([`dma::Segment`]), field access into DMA'd spec structures
//!   ([`bytes::ByteSource`]);
//! * waiting: labelled, bounded waits ([`wait`], [`Bound`]) and running
//!   futures without an executor ([`exec`], [`time::Deadline`]);
//! * errors and observation: the shared error shape ([`Error`],
//!   [`errors!`]), [`event::Event`]s, lifecycle stages ([`lifecycle`],
//!   [`staged!`]) and [`log!`];
//! * identity: quirk bit sets ([`flags!`](macro@crate::flags)), PCI ids and
//!   configuration space ([`pci`]: capability walks, MSI-X, the PCIe
//!   capability, [`pci::PciKey`], [`pci::vendor`]), AMBA PrimeCell ids
//!   ([`amba::AmbaId`]), I/O ports as an `Mmio` region
//!   ([`portio::PortWindow`]);
//! * the no-op environment benches and tests measure against
//!   ([`hal::NopHal`], [`ArrayMmio`], [`dma::HostDma`]) and
//!   [`testing::assert_send`].
//!
//! Because every trait is a generic parameter and every method is small and
//! `#[inline]`, a release build monomorphises the driver against the caller's
//! implementation and the abstraction has no runtime cost: an MMIO read in
//! the driver *is* the caller's volatile load, and an event nobody enabled
//! is no code at all.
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
//! whose only source of `Pending` is [`hal::Sleep::sleep`]. The caller drives
//! them with whatever it has: an executor, the poll loop of [`exec::Task`],
//! or a blocking sleep under [`hal::block_on`].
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
pub mod crc16;
pub mod crc32;
pub mod dma;
pub mod error;
pub mod event;
pub mod exec;
pub mod flags;
pub mod hal;
pub mod irq;
pub mod lifecycle;
pub mod mmio;
pub mod pci;
pub mod portio;
pub mod regmap;
pub mod ring;
pub mod tags;
pub mod testing;
pub mod time;
pub mod wait;

#[cfg(kani)]
mod proofs;
#[cfg(kani)]
pub mod stubs;

/// The device name `hw`'s own tests of `errors!`, `staged!` and `log!` see as
/// `crate::DEVICE`.
#[cfg(test)]
const DEVICE: &str = "test";

pub use amba::{AmbaId, AmbaVocab, NotAmba};
pub use array_mmio::ArrayMmio;
pub use bits::{Bits, Field, Register};
pub use bytes::{ByteSource, DmaBytes};
pub use dma::{BusAddr, DmaBuffer, Segment};
pub use error::{Error, Kind, Timeout};
pub use event::{Event, Label, ignore};
pub use hal::{Barrier, Clock, Diag, Fence, Hal, Level, NopHal, Sleep};
pub use lifecycle::{Stage, Staged};
pub use mmio::{Mmio, Reg, Window};
pub use pci::{Capabilities, Capability, MsiMsg, MsixCap, MsixTable, PciConfig, PciId, PciKey};
pub use portio::{PortIo, PortWindow};
pub use regmap::{RegInfo, RegMap};
pub use ring::{
    ConstShift, DescRing, DynShift, EntryShift, PhaseRing, Ring, RingError, Slot, WordRing,
};
pub use tags::TagSet;
pub use time::Instant;
pub use wait::{Bound, Waited};
