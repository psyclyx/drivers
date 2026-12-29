//! # halos-smmu-v3
//!
//! A pure, verified, `no_std` driver for the Arm System MMU version 3: the
//! hardware knowledge of Linux `drivers/iommu/arm/arm-smmu-v3/arm-smmu-v3.c`
//! (with `arm-smmu-v3.h`) and the stage-1 half of
//! `drivers/iommu/io-pgtable-arm.c`, without the kernel: no `iommu_ops`, no
//! IOMMU groups, no `iommu_domain` allocation, no MSI or IRQ plumbing, no
//! lock-free shared command queue, no SVA.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the register map (`ARM_SMMU_*`) and `bitfield!` types with Linux's names |
//! | [`wire`] | queue positions, commands, events, STEs, CDs, LPAE PTEs, the hitless entry-update planner, TLBI range arithmetic (pure) |
//! | [`caps`] | `IDR0..5` decoded into [`Caps`] (pure) |
//! | [`quirks`] | firmware options and the `IIDR` errata table |
//! | [`queue`] | [`CmdQueue`] (sync submit/poll, `async` issue) and [`EventQueue`] |
//! | [`strtab`] | the [`StreamTable`] (linear or two-level) and STE updates |
//! | [`cdtab`] | a linear [`CdTable`] and CD updates |
//! | [`domain`] | a stage-1 [`Domain`]: page tables in caller pages, map/unmap |
//! | [`context`] | [`S1Context`]: a domain with its own context descriptor, attachable through [`iommu::Attach`] |
//! | [`ctrl`] | [`Controller`] (attach, enable, disable, GBPA), [`IrqHandle`], [`Config`], [`Timeouts`] |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! Carved by who touches what, not by Linux's `struct arm_smmu_device`:
//!
//! * one [`Controller<M>`](Controller): the register handle, the decoded
//!   [`Caps`] and the lifecycle [`State`]. Control context.
//! * one [`CmdQueue<M, D>`](CmdQueue): the command ring memory and its
//!   indices. Whoever issues invalidations owns it (the control task, or a
//!   lock the caller puts around it); every STE/CD write and every unmap's
//!   invalidation goes through it.
//! * one [`EventQueue<M, D>`](EventQueue): fault records. Whoever handles
//!   the event interrupt (or polls) owns it.
//! * one [`StreamTable<D, L2>`](StreamTable): StreamID → STE memory, with
//!   up to `L2` caller level-2 tables.
//! * a [`CdTable<D>`](CdTable) per translated master, and a
//!   [`Domain<D, N>`](Domain) per address space, each owning its memory.
//! * the [`IrqHandle<M>`](IrqHandle) (`Clone`): register handle only.
//!
//! The device's DMA addresses are the caller's business too: the driver
//! never sees payload buffers. An embedder maps a buffer into a domain
//! ([`Domain::map`]) and hands the device the IOVA.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Every mutation takes `&mut
//! self`, so the caller chooses the exclusion: typically the control task
//! owns the controller, the stream table and the command queue; a
//! domain's owner calls `map` freely (no invalidation is needed) and hands
//! each `unmap`'s [`Flush`] to the command queue's owner; the event
//! interrupt owns the event queue. Linux shares one command queue between
//! all CPUs lock-free; here the queue is a value, and a caller that wants
//! several submitters wraps it in its own lock.
//!
//! Memory ordering is the driver's: every write that hands memory to the
//! SMMU (a command, an STE, a CD, a level-1 descriptor, a page-table
//! entry) is `sync_for_device`d and fenced before the register write or the
//! entry store that publishes it; every record read from the event queue
//! is fenced after the index that announced it and `sync_for_cpu`d.
//!
//! The SMMU reads STEs, CDs and PTEs with 64-bit single-copy atomicity
//! only: the caller's [`DmaBuffer::write_u64_le`](hw::DmaBuffer::write_u64_le)
//! must be one 64-bit store (it is for `hal-baremetal`'s `CoherentDma`).
//!
//! ## Waiting
//!
//! [`CmdQueue::submit`]/[`CmdQueue::poll`], [`EventQueue::pop`],
//! [`Domain::map`]/[`Domain::unmap`] and [`IrqHandle::take_irq`] never wait.
//! The control path is `async fn` and yields only in
//! [`Sleep::sleep`](hw::Sleep::sleep) inside labelled waits bounded by
//! [`Timeouts`]: `CR0ACK`, `IRQ_CTRLACK`, `GBPA.Update`, `CMD_SYNC`
//! consumption. A timed-out or failed wait reports `Event::Waited`; the
//! driver logs no timeouts.
//!
//! ## Interrupts
//!
//! The SMMU raises GERROR, EVTQ (and PRIQ) interrupts, wired or MSI.
//! [`IrqHandle::take_irq`] reads `GERROR`/`GERRORN` and the event queue
//! indices and writes nothing; the owner applies what it found with
//! [`Controller::on_irq`] (Service Failure Mode → [`Escalation::Disable`]),
//! drains [`EventQueue::pop`], and hands the active errors to the command
//! queue's owner, who acknowledges them ([`CmdQueue::acknowledge`]: skip a
//! failed command, then one `GERRORN` write; [`CmdQueue::poll`] does the
//! command-error part by itself for a polled system). The queue is
//! `GERRORN`'s only writer, so two CPUs never undo each other's
//! acknowledgement.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (reads `IDR0/1/3/5`, `IIDR`, `CR0`; writes nothing), [`CmdQueue::new`], [`EventQueue::new`], [`StreamTable::linear`]/[`two_level`](StreamTable::two_level) | `arm_smmu_device_hw_probe()`, `arm_smmu_init_structures()` |
//! | handoff | [`Controller::enable`] aborts traffic through `GBPA` if `SMMUEN` was left on ([`Controller::enabled_at_attach`]) | `arm_smmu_device_reset()`: "SMMU currently enabled! Resetting..." |
//! | reset | [`Controller::enable`] first clears `CR0` | `arm_smmu_device_disable()` |
//! | configure | `enable` programs `CR1`, `CR2`, the stream table and queues, `CFGI_ALL`, `TLBI_NSNH_ALL`; [`StreamTable::write_ste`], [`CdTable::write_cd`], [`Domain::map`] | `arm_smmu_device_reset()`, `arm_smmu_attach_dev()`, `arm_lpae_map_pages()` |
//! | start | `enable` sets `SMMUEN` | `arm_smmu_device_reset()` |
//! | stop | [`Controller::disable`] | `arm_smmu_device_shutdown()` |
//! | recover | [`Controller::on_irq`] → [`Escalation::Disable`]; `enable` again | `arm_smmu_gerror_handler()` (SFM) |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! cfg   = Config::for_firmware(&Firmware { coherent, properties, .. })
//! smmu  = Controller::new(regs.clone(), cfg)?                        // IDRs, IIDR errata
//! caps  = *smmu.caps()
//! cmdq  = CmdQueue::new(regs.clone(), cmdq_mem, &caps, cfg.timeouts.sync)?
//! evtq  = EventQueue::new(regs.clone(), evtq_mem, &caps)?
//! st    = StreamTable::<_, 4>::two_level(l1_mem, &caps, caps.sid_bits)?
//! st.add_l2(&hal, bus, l2_mem, &Ste::bypass(&caps.stream_opts()))?   // per PCI bus
//! smmu.enable(&hal, &mut cmdq, &mut evtq, &st).await?                  // arm_smmu_device_reset
//!
//! attach a device (StreamID sid) to a new stage-1 domain:
//!   dom = Domain::<_, 16>::new(root_page, DomainConfig::s1(&caps, asid)?)?; dom.give(page)…
//!   cdt = CdTable::new(cd_mem, 0)?
//!   cdt.write_cd(&hal, &mut cmdq, &[sid], 0, &dom.cd()).await?
//!   st.write_ste(&hal, &mut cmdq, sid, &Ste::cdtable(cdt.ptr(), S1Dss::Ssid0, false, &caps.stream_opts())).await?
//! dma: dom.map(&hal, iova, pa, len, Prot::READ | Prot::WRITE)?; give the device `iova`   // iommu::Prot
//! unmap: f = dom.unmap(iova, len)?; cmdq.invalidate(&hal, &f.request).await?; dom.flushed(f)
//! irq:  i = irqh.take_irq(); if smmu.on_irq(i) == Escalation::Disable { smmu.disable(&hal).await? }
//!       cmdq.acknowledge(&hal, i.gerror)?                                 // the cmdq owner's context
//!       while let Some(e) = evtq.pop(&hal)? { report(e) }; evtq.take_overflow()
//! stop: st.write_ste(.., sid, &Ste::bypass(..)) then smmu.disable(&hal).await?
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "smmu-v3";

#[cfg(test)]
extern crate std;

pub mod caps;
pub mod cdtab;
pub mod context;
pub mod ctrl;
pub mod domain;
pub mod error;
pub mod queue;
pub mod quirks;
pub mod regs;
pub mod strtab;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use caps::{Caps, Features, IdRegs};
pub use cdtab::CdTable;
pub use context::S1Context;
pub use ctrl::{Config, Controller, Escalation, Irq, IrqHandle, State, Timeouts};
pub use domain::{Domain, DomainConfig, Flush};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use queue::{CmdError, CmdQueue, CmdQueueState, EventQueue, Ticket};
pub use quirks::{Firmware, Options};
pub use strtab::StreamTable;
pub use wire::ste::{CdTablePtr, S1Dss, StreamOpts};
pub use wire::tlbi::Request;
pub use wire::{Cd, Cmd, Event, EventId, Pte, Ste};
