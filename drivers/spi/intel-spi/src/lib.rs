//! # halos-intel-spi
//!
//! A pure, verified, `no_std` driver for the Intel PCH/PCU SPI flash
//! controller (the "SPI flash" function that holds the BIOS): the
//! hardware knowledge of Linux `drivers/spi/spi-intel.c` and
//! `spi-intel-pci.c`, plus the part of the spi-nor core
//! (`drivers/mtd/spi-nor/core.c`) that drives a flash through it, without
//! the kernel: no `spi_controller`, no MTD, no sysfs. The flash itself is
//! described by `halos-spi-nor` (JESD216 SFDP, erase selection), a `spec`
//! crate any SPI controller driver can share.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the register block with Linux's names, a map per generation, the `HSFSTS_CTL`/`SSFSTS_CTL`/`FREG`/`PR`/`FRACC`/`VSCC` bit fields |
//! | [`wire`] | pure: cycle control words, the 64-byte / 4 KiB block split, the FIFO packing, `OPMENU`/`PREOP`, the flash descriptor, regions, permissions, protected ranges, the partition rule, the operation table |
//! | [`quirks`] | `enum intel_spi_type` as [`Kind`] and its [`Layout`], `intel_spi_pci_ids[]` |
//! | [`ctrl`] | [`Config`]/[`Timeouts`], [`Controller`]: attach, `init_pci` (BCR), `init`, the descriptor and partition |
//! | [`seq`] | the hardware and software sequencer cycles and [`Controller::exec`] |
//! | [`flash`] | the spi-nor core's use of the controller: probe (RDID, SFDP), ready wait, read, page program, erase |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over the controller's
//! registers (PCI BAR 0; on Baytrail and Lynx Point the SPIBAR behind the
//! LPC bridge), `Sleep + Diag` for waiting and logging, and, on PCI,
//! [`PciConfig`](hw::PciConfig) for the `BCR` write-protect bit. There is
//! no DMA and no interrupt: data moves through the 64-byte `FDATA` FIFO
//! and every cycle is polled.
//!
//! * one [`Controller<M>`]: the register handle, the [`Config`], what it
//!   found ([`Detected`]: lock state, sequencer choice, descriptor,
//!   regions, partition, flash parameters) and the pending atomic prefix
//!   opcode of the software sequencer.
//! * the caller's buffers, borrowed for one operation.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. The controller runs one cycle
//! at a time and every method takes `&mut self`: Linux's `spi_controller`
//! bus lock and the spi-nor core's `nor->lock` are the caller's `&mut`.
//! The platform firmware (SMM) may also use the controller; Linux does
//! not arbitrate with it either.
//!
//! ## Waiting
//!
//! Each cycle waits for `SCIP` to clear through `hw::wait::bit` under
//! [`Timeouts::cycle`] (Linux's 5 s `INTEL_SPI_TIMEOUT`); a program or
//! erase then polls the flash's `WIP` through RDSR under
//! [`Timeouts::ready`] (`wait::Paced`, the spi-nor core's 40 s).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (reads `HSFSTS_CTL`, `LVSCC`/`UVSCC`, the locked `OPMENU`; writes nothing); [`Config::for_pci`] | `intel_spi_pci_probe` → `intel_spi_probe` → `intel_spi_init` (reads) |
//! | handoff | [`Controller::init_pci`]: `BCR.WPD` when [`Config::writeable`] | `intel_spi_set_writeable` |
//! | reset | none: the controller has no reset Linux uses | |
//! | configure | [`Controller::init`] (`#SMI` off), [`Controller::probe_layout`] (descriptor, regions, partition) | `intel_spi_init` (writes), `intel_spi_populate_chip` |
//! | start | [`Controller::probe_flash`], then [`Controller::read`] / [`write`](Controller::write) / [`erase`](Controller::erase) / [`exec`](Controller::exec) | `spi_nor_scan`, `spi_nor_read`/`_write`/`_erase`, `intel_spi_exec_mem_op` |
//! | stop | drop: nothing to quiesce | `devm` teardown |
//! | recover | none: a failed cycle is reported (`Fault::Cycle`/`Fault::Access`) and the next one clears the status | |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (PCI):
//!   cfg = Config::for_pci(PciKey::read_from(&pci))?        // None: not ours
//!   cfg = if user_allows_writes { cfg.writeable() } else { cfg }
//!   spi = Controller::new(bar0, cfg)?                       // Gone on all ones
//!   spi.init_pci(hal, &pci);                                // BCR.WPD (writeable only)
//!   spi.init(hal)?;                                         // #SMI off
//!   let part = spi.probe_layout(hal).await?;                // descriptor, regions, partition
//!   let flash = spi.probe_flash(hal).await?;                // RDID, SFDP, read/erase choice
//! use:
//!   spi.read(hal, addr, &mut buf).await?;
//!   spi.erase(hal, addr, len).await?;                       // refused when part.read_only
//!   spi.write(hal, addr, &data).await?;
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "intel-spi";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod flash;
pub mod quirks;
pub mod regs;
pub mod seq;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, Detected, Flash, State, Timeouts, erase_mode};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use quirks::{Kind, Layout, board_for};
pub use seq::Data;
pub use wire::{FCycle, MemOp, Partition};
