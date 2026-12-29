//! # halos-amd-iommu
//!
//! A pure, verified, `no_std` driver for AMD I/O Virtualization Technology
//! (AMD-Vi) IOMMUs: the hardware knowledge of Linux `drivers/iommu/amd/`
//! (`init.c`, `iommu.c`, `amd_iommu_types.h`) and of the AMD v1 page-table
//! format (`drivers/iommu/generic_pt/fmt/amdv1.h`), without the kernel: no
//! IOMMU core, no `struct amd_iommu` with sixty fields, no `iommu->lock`,
//! no per-segment rlookup tables. Every register sequence, bound and
//! policy is Linux's, cited where it is used; where Linux is silent the
//! AMD IOMMU specification is.
//!
//! Scope: host (v1) translation: the ACPI IVRS table, the extended
//! features and PCI capability, device table entries (translated,
//! pass-through, blocked) written in Linux's order, the command buffer
//! (`COMPLETION_WAIT` with a store, `INVALIDATE_DEVTAB_ENTRY`,
//! `INVALIDATE_IOMMU_PAGES`, `INVALIDATE_IOTLB_PAGES`,
//! `INVALIDATE_IOMMU_ALL`), the event log, v1 page tables with every page
//! size the format has, enable and disable. Interrupt remapping, guest
//! (v2) tables and PASIDs, PPR and GA logs, ATS and performance counters
//! are not covered (see the README's known gaps).
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the `MMIO_*` map and `bitfield!` types (`Control`, `Status`, `Efr`, the base registers) |
//! | [`wire`] | pure codecs: the IVRS table, [`Features`] and the PCI capability, [`Dte`], [`Cmd`] and the invalidation address, [`Event`], v1 [`Pte`]s and walk index math, the [`Flush`] a change owes |
//! | [`ctrl`] | [`Controller<M>`](ctrl::Controller): attach, `init_pci` (errata), handoff, enable, disable, event-log restart; [`IrqHandle`] / [`take_irq`](ctrl::IrqHandle::take_irq) |
//! | [`table`] | [`DeviceTable<D>`](table::DeviceTable): DTEs; attach, pass through, block |
//! | [`domain`] | [`Domain<D>`](domain::Domain): one v1 table in a page pool; map / unmap / translate |
//! | [`cmdbuf`] | [`CmdBuffer<M, D>`](cmdbuf::CmdBuffer): sync `submit`/`poll` plus `async invalidate` |
//! | [`evtlog`] | [`EventLog<M, D>`](evtlog::EventLog): `pop` |
//! | [`quirks`] | Linux's CPU errata and the RD890 as a `flags!` set |
//! | [`subsys`] | the shared [`iommu`] contracts over these values |
//! | [`error`] | the error vocabulary |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over the IOMMU's register
//! window (the IVHD's base, `0xfed80000` on QEMU), [`DmaBuffer`](hw::DmaBuffer)
//! over memory the IOMMU reads or writes, [`Barrier`](hw::Barrier) for the
//! fences, and [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the control
//! path's waits. Each value owns only what it touches:
//!
//! * one [`Controller<M>`](ctrl::Controller): the register handle, the
//!   features, the configuration, the lifecycle state. No memory.
//! * one [`DeviceTable<D>`](table::DeviceTable): whoever attaches devices.
//! * any number of [`Domain<D>`](domain::Domain)s: whoever maps DMA for the
//!   devices in each (a kernel's DMA API); map and unmap are sync and never
//!   touch a register.
//! * one [`CmdBuffer<M, D>`](cmdbuf::CmdBuffer): ring, semaphore, a
//!   register handle for `CMD_HEAD`/`CMD_TAIL`/`STATUS`. Whoever applies
//!   flushes.
//! * one [`EventLog<M, D>`](evtlog::EventLog): whoever handles the event
//!   interrupt (or polls).
//! * an [`IrqHandle<M>`](ctrl::IrqHandle) (`Clone`): `STATUS` only.
//!
//! Table changes never invalidate anything themselves: each returns a
//! [`Flush`] (device table entry, old domain, page range, chosen by
//! Linux's rules for `NpCache`), which the owner of the command buffer
//! applies ([`CmdBuffer::invalidate`](cmdbuf::CmdBuffer::invalidate), or the
//! sync [`submit`](cmdbuf::CmdBuffer::submit)/[`poll`](cmdbuf::CmdBuffer::poll)
//! pair). Several can be [merged](wire::Flush::merge) behind one wait.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes `&mut
//! self`. Linux's `iommu->lock` serialises command submitters: here the
//! command buffer is one value with one owner, and the sync pair makes
//! funnelling requests to it cheap. A domain's map and unmap need the
//! domain value (Linux's `pdom->lock`). `dte_lock` becomes the device
//! table's `&mut`. The `IrqHandle` touches only `STATUS`; the event log's
//! owner drains it.
//!
//! Memory ordering is the driver's: every register write that can make
//! table, buffer or log memory live (`DEV_TABLE`, `CMD_BUF`, `EVT_BUF`,
//! `CONTROL`, `CMD_TAIL`, `EVT_HEAD`) follows a [`Fence::DmaWrite`](hw::Fence)
//! (or `Full`); a DTE's halves are written with a fence between, the half
//! holding `V` last when setting it (Linux `update_dte256()`); every table
//! write is published with `sync_for_device`, every read of memory the
//! IOMMU writes (the semaphore, event records) is preceded by
//! `sync_for_cpu` and followed by [`Fence::DmaRead`](hw::Fence).
//!
//! The IOMMU reads PTEs and DTE quadwords with 64-bit atomicity: the
//! caller's [`DmaBuffer::write_u64_le`](hw::DmaBuffer::write_u64_le) must be
//! one 64-bit store (it is for `hal-baremetal`'s `CoherentDma`).
//!
//! ## Waiting
//!
//! Map, unmap, attach, detach, `submit`, `poll`, `pop` and `take_irq` never
//! wait. Control-path methods are `async fn` and yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep), each wait labelled ([`error::Wait`])
//! and bounded by [`ctrl::Timeouts`] (Linux's `LOOP_TIMEOUT` of 100 ms for
//! completion waits and command space).
//!
//! ## Interrupts
//!
//! The IOMMU raises one MSI (its PCI function's MSI capability, which the
//! embedder programs) for event, PPR and GA log activity and for
//! completion waits that ask for it. Its handler calls
//! [`IrqHandle::take_irq`](ctrl::IrqHandle::take_irq) (read `STATUS`,
//! acknowledge, read again), drains the [`EventLog`] and
//! hands the [`Irq`] to [`Controller::on_irq`](ctrl::Controller::on_irq),
//! which says whether the log needs restarting after an overflow. Command
//! completion is polled through the semaphore.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `CONTROL`, `EFR`; writes nothing), [`init_pci`](ctrl::Controller::init_pci) | `init_iommu_one()`, `iommu_init_pci()` |
//! | handoff | [`handoff`](ctrl::Controller::handoff) (translation, command buffer and logs off) | `init_iommu_one_late()`, `iommu_disable()` |
//! | reset | none beyond handoff (the IOMMU has no reset) | |
//! | configure | [`DeviceTable::new`](table::DeviceTable::new), [`block_all`](table::DeviceTable::block_all), [`Domain::map`](domain::Domain::map), [`DeviceTable::attach`](table::DeviceTable::attach) | `init_device_table_dma()`, `iommu_map()`, `set_dte_entry()` |
//! | start | [`enable`](ctrl::Controller::enable) | `early_enable_iommu()`, `iommu_enable_event_buffer()` |
//! | stop | [`disable`](ctrl::Controller::disable) | `iommu_disable()` |
//! | recover | [`handoff`](ctrl::Controller::handoff) from [`State::Failed`]; [`reset_cmd_buffer`](ctrl::Controller::reset_cmd_buffer) after a stopped command buffer; [`restart_event_log`](ctrl::Controller::restart_event_log) after an overflow | `amd_iommu_reset_cmd_buffer()`, `amd_iommu_restart_event_logging()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! boot:
//!   ivrs = wire::ivrs::Ivrs::parse(acpi_table_bytes)?            // the embedder found "IVRS"
//!   for unit in ivrs.units():                                     // IVHD: register base, cap_ptr, devid
//!     cfg  = Config::for_pci(PciKey::read_from(&iommu_fn_cfg), cpu)?.with_ivrs(&ivrs, &unit)?
//!     ctrl = Controller::new(map(unit.mmio_base, MMIO_WINDOW), cfg)?
//!     ctrl.init_pci(hal, &iommu_fn_cfg, unit.cap_ptr)?
//!     ctrl.handoff(hal).await?
//!     table = DeviceTable::new(pages(table_bytes(cfg.last_devid, ctrl.force_max_dev_table())), ..)?
//!     table.block_all(hal)                                        // Linux's default: no DMA
//!     for r in unit.ranges(last): table.apply_acpi(hal, &r)       // IVHD DTE flags
//!     cmd  = CmdBuffer::new(regs, page_8k, sem, cfg.timeouts)?;  log = EventLog::new(regs, page_8k)?
//!     ctrl.enable(hal, &table, &mut cmd, &mut log).await?
//!     for each device: dom = Domain::new(pool, domid, 3, &ctrl.unit())?
//!                      f = table.attach(hal, devid, dom.domid(), dom.mode(), dom.root())?; cmd.invalidate(hal, &f).await?
//!                      (or table.pass_through(..) for the identity domain)
//!     for m in ivrs.memory_definitions(): dom.map(m.start, m.start, ..) for its devices
//!
//! DMA API (owner of a domain):  if let Some(f) = dom.map(hal, iova, pa, len, perms)? { cmd.invalidate(hal, &f).await? }
//! unmap:                        f = dom.unmap(iova, len)?; cmd.invalidate(hal, &f).await? before reusing the IOVA
//! irq:                          i = irqh.take_irq(); log.drain(hal, |e| report(e))?;
//!                               if ctrl.on_irq(hal, i) == Escalation::RestartEventLog { ctrl.restart_event_log(hal)? }
//! shutdown:                     ctrl.disable(hal).await?
//! teardown:                     table.into_buffer(), dom.into_buffer(), cmd.into_buffers(), log.into_buffer()
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "amd-iommu";

#[cfg(test)]
extern crate std;

pub mod cmdbuf;
pub mod ctrl;
pub mod domain;
pub mod error;
pub mod evtlog;
pub mod quirks;
pub mod regs;
pub mod subsys;
pub mod table;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use cmdbuf::{CmdBuffer, CmdBufferState, Ticket};
pub use ctrl::{Config, Controller, Detected, Escalation, Irq, IrqHandle, State, Timeouts, Unit};
pub use domain::{Domain, Translation};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use evtlog::{EventLog, Popped};
pub use quirks::{Cpu, Quirks};
pub use table::DeviceTable;
pub use wire::{Cmd, Dte, Event, EventKind, Features, Flush, Perms, Pte};
