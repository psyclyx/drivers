//! # halos-intel-iommu
//!
//! A pure, verified, `no_std` driver for Intel VT-d DMA remapping
//! hardware: the hardware knowledge of Linux `drivers/iommu/intel/`
//! (`iommu.c`, `dmar.c`, `cache.c`, the second-stage page-table format)
//! without the kernel: no IOMMU core, no `struct dmar_domain` with forty
//! fields, no `register_lock`, no `iommu->flush` function pointers. Every
//! register sequence, bound and policy is Linux's, cited where it is used;
//! where Linux is silent the VT-d specification is.
//!
//! Scope: legacy-mode (non-scalable) translation: root and context
//! tables, second-level page tables (3, 4 or 5 levels from `CAP.SAGAW`,
//! 2 MiB and 1 GiB pages from `CAP.SLLPS`), pass-through context entries,
//! register-based and queued invalidation with caching-mode rules, fault
//! recording, and the ACPI DMAR table. Interrupt remapping, scalable mode
//! (PASID tables, first-level tables), device-TLBs/ATS and page requests
//! are not covered (see the README's known gaps).
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the `DMAR_*_REG` map and `bitfield!` types (`Cap`, `Ecap`, `Gcmd`, `Gsts`, `Ccmd`, `Fsts`, `Iqa`, `Iotlb`, ...) |
//! | [`wire`] | pure codecs: [`Caps`] decoding and AGAW choice, root/context entries, second-level PTEs and walk index math, invalidation descriptors and [`Flush`] policy, fault records and Linux's reason table, the ACPI DMAR table |
//! | [`ctrl`] | [`Controller<M>`](ctrl::Controller): handoff, `SRTP`, `TE`, `QIE`, `WBF`, `PMEN` handshakes, register-based invalidation; [`IrqHandle`] / [`take_irq`](ctrl::IrqHandle::take_irq) for faults |
//! | [`table`] | [`RootTable<D>`](table::RootTable): the root table and context tables in one buffer; attach / detach a requester |
//! | [`domain`] | [`Domain<D>`](domain::Domain): one second-level table in a page pool; map / unmap / translate |
//! | [`qi`] | [`InvQueue<M, D>`](qi::InvQueue): queued invalidation, sync `submit`/`poll` plus `async invalidate` |
//! | [`quirks`] | Linux's platform fixups as a `flags!` set keyed on `PciKey` |
//! | [`subsys`] | the shared [`iommu`] contracts over these values; [`Queued`] (a controller with its queue as one invalidator) |
//! | [`error`] | the error vocabulary |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over the unit's register page
//! (the DRHD address, `0xfed90000` on QEMU's q35), [`DmaBuffer`](hw::DmaBuffer)
//! over memory the unit reads (tables, the queue), [`Barrier`](hw::Barrier)
//! for the fences, and [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the
//! control path's waits. Every value is separate and owns only what it
//! touches:
//!
//! * one [`Controller<M>`](ctrl::Controller) per unit: the register handle,
//!   the decoded capabilities, the persistent `GCMD` bits and the
//!   lifecycle state. No memory.
//! * one [`RootTable<D>`](table::RootTable): root page plus context pages.
//!   Whoever attaches devices owns it.
//! * any number of [`Domain<D>`](domain::Domain)s, each a page pool and a
//!   domain id. Whoever maps DMA for the devices in that domain owns it
//!   (the DMA API layer of a kernel); map and unmap are sync, never wait
//!   and never touch a register.
//! * at most one [`InvQueue<M, D>`](qi::InvQueue): ring, status dword and a
//!   register handle for `IQT`/`IQH`/`FSTS`.
//! * an [`IrqHandle<M>`](ctrl::IrqHandle) for the fault interrupt.
//!
//! Table changes never flush anything themselves: each returns a
//! [`Flush`] (write buffer, context cache, IOTLB, chosen by
//! Linux's rules for `CAP.CM`, `CAP.RWBF`, `CAP.PSI`, `CAP.MAMV`), which the
//! owner applies through [`Controller::invalidate`](ctrl::Controller::invalidate)
//! (registers), [`InvQueue::invalidate`](qi::InvQueue::invalidate) or the
//! sync [`InvQueue::submit`](qi::InvQueue::submit)/[`poll`](qi::InvQueue::poll)
//! pair. Several changes can be [`merged`](wire::Flush::merge) behind one.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes `&mut
//! self`. Linux's `register_lock` serialises `GCMD` writes against each
//! other: here they all go through the one `Controller`. `iommu->lock`
//! protects the context tables: here they are one `RootTable` value. A
//! domain's map/unmap need the domain value, so concurrent mappers of one
//! domain need the caller's exclusion (Linux's page-table code uses
//! atomics per entry instead). The `InvQueue` is one value with one owner;
//! a kernel with several CPUs flushing puts it behind its own lock or
//! funnels requests to one context, which the sync `submit`/`poll` pair
//! makes cheap. The `IrqHandle` touches only the fault registers.
//!
//! Memory ordering is the driver's: every register write that can make
//! table or queue memory live (`RTADDR`/`GCMD`, `CCMD`, `IOTLB`, `IQA`,
//! `IQT`) is preceded by [`Fence::DmaWrite`](hw::Fence), a context entry's
//! present bit is written after a fence that orders the rest of the entry
//! (`context_set_present()`'s `dma_wmb()`), and every table write is
//! published with `sync_for_device` (Linux `clflush_cache_range()` on
//! units without `ECAP.C`).
//!
//! ## Waiting
//!
//! Map, unmap, attach, detach, `submit`, `poll` and `take_irq` never wait.
//! Control-path methods are `async fn` and yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep), each wait labelled ([`error::Wait`])
//! and bounded by [`ctrl::Timeouts`] (Linux's 10 s
//! `DMAR_OPERATION_TIMEOUT`).
//!
//! ## Interrupts
//!
//! The unit raises one fault event (an MSI it is programmed with through
//! [`set_fault_msi`](ctrl::Controller::set_fault_msi)). Its handler calls
//! [`IrqHandle::take_irq`](ctrl::IrqHandle::take_irq), which reads `FSTS`,
//! reads and clears the fault records and acknowledges, returning plain
//! data ([`ctrl::Irq`]) for the owner to log or act on. Queue errors in
//! `FSTS` are the queue's: its `poll` sees them.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `GSTS`, `VER`, `CAP`, `ECAP`; writes nothing) | `alloc_iommu()`, `iommu_calculate_agaw()` |
//! | handoff | [`handoff`](ctrl::Controller::handoff) (clear stale faults, queue off, translation off) | `intel_iommu_init_qi()`, `init_translation_status()` |
//! | reset | none beyond handoff (the unit has no reset) | |
//! | configure | [`set_root_table`](ctrl::Controller::set_root_table), [`enable_queue`](ctrl::Controller::enable_queue), [`RootTable::attach`](table::RootTable::attach), [`Domain::map`](domain::Domain::map) | `init_dmars()`, `iommu_set_root_entry()`, `dmar_enable_qi()`, `domain_context_mapping_one()` |
//! | start | [`enable_translation`](ctrl::Controller::enable_translation) | `iommu_enable_translation()` |
//! | stop | [`disable_translation`](ctrl::Controller::disable_translation), [`disable_queue`](ctrl::Controller::disable_queue) | `intel_iommu_shutdown()` |
//! | recover | [`handoff`](ctrl::Controller::handoff) again from [`State::Failed`] | (Linux panics) |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! boot:
//!   dmar = wire::dmar::Dmar::parse(acpi_table_bytes)?          // the embedder found "DMAR"
//!   for unit in dmar.units():                                   // DRHD: register base, scope
//!     cfg  = Config::for_platform(pci_functions.map(PciKey::read_from))
//!     ctrl = Controller::new(map(unit.address), cfg)?
//!     ctrl.handoff(hal).await?
//!     root = RootTable::new(pages(1 + buses))?
//!     q    = InvQueue::new(ctrl.mmio().clone(), page, status, &ctrl.unit(), cfg.timeouts)?
//!     ctrl.enable_queue(hal, &mut q).await?                      // if caps().queued_invalidation()
//!     f = ctrl.set_root_table(hal, &root).await?;  ctrl.invalidate_queued(hal, &mut q, f).await?
//!     for each device: identity/pass-through: root.attach(hal, &unit, sid, ContextEntry::pass_through(1, max_agaw))
//!                      translated: dom = Domain::new(pool, did, &unit)?;  root.attach(hal, &unit, sid, dom.context_entry())
//!                      (apply each returned Flush)
//!     for each RMRR: dom.map(rmrr.base, rmrr.base, len, Perms::RW) for its devices
//!     ctrl.enable_translation(hal).await?
//!
//! DMA API (owner of a domain):  f = dom.map(hal, iova, pa, len, perms)?; apply f (often nothing);
//!                               hand the device `iova`
//! unmap:                        f = dom.unmap(iova, len)?; apply f before reusing the pages
//! fault IRQ:                    for f in irq.take_irq().faults() { log f }   // Linux's line, via Display
//! shutdown:                     ctrl.disable_translation(hal).await?; ctrl.disable_queue(hal).await?
//! teardown:                     root.into_buffer(), dom.into_buffer(), q.into_buffers()
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "intel-iommu";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod domain;
pub mod error;
pub mod qi;
pub mod quirks;
pub mod regs;
pub mod subsys;
pub mod table;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, Irq, IrqHandle, State, Timeouts, Unit};
pub use domain::{Domain, Translation};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use qi::{InvQueue, Ticket};
pub use quirks::Quirks;
pub use subsys::Queued;
pub use table::RootTable;
pub use wire::{Agaw, Caps, ContextEntry, FaultRecord, Flush, Perms, SourceId};
