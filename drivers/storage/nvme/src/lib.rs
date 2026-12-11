//! # pure-nvme
//!
//! A pure, verified, `no_std` NVMe over PCIe host driver: the hardware
//! knowledge of Linux `drivers/nvme/host/pci.c` and `core.c`, without the
//! kernel. Every register layout, initialisation ordering, timeout, quirk
//! and recovery decision is taken from Linux (and the NVMe base
//! specification) and cited where it is used; nothing of Linux's structure
//! (blk-mq, workqueues, IRQ plumbing, DMA pools) is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | register map, `Reg` consts and `bitfield!` types |
//! | [`wire`] | SQE/CQE/identify/feature encode and decode, usable alone |
//! | [`prp`] | PRP list and SGL construction from `hw::Segment`s |
//! | [`queue`] | SQ (a `hw::DescRing`) and CQ (a `PhaseRing`) over `DmaBuffer` |
//! | [`ctrl`] | the async control path and controller state machine |
//! | [`io`] | the sync data path |
//! | [`quirks`] | Linux's quirk tables as data (`hw::flags!`, keyed on `PciId`) |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements three traits from `pure-hw`: [`Mmio`](hw::Mmio)
//! over the controller's BAR0, [`DmaBuffer`](hw::DmaBuffer) over memory
//! the device can reach, and [`Hal`](hw::Hal) for the clock, sleeping,
//! barriers and logging. Every mutable piece of driver state is a value the
//! caller owns and can protect however it likes:
//!
//! * one [`Controller<H>`](ctrl::Controller): the register handle, the admin
//!   queue memory, the controller state machine ([`State`]: the one piece
//!   of lifecycle state the hardware does not expose, needed because admin
//!   commands are legal only when `Ready`) and every control-path
//!   operation. Driven by one task.
//! * zero or more [`IoQueuePair<H>`](io::IoQueuePair)s: each owns its SQ and
//!   CQ memory and a register handle for its doorbells, and is the unit of
//!   exclusive access on the data path (one per CPU, or whatever the
//!   caller's concurrency domain is).
//! * the command id space: the driver never allocates or interprets cids on
//!   the I/O path; the caller's request table does.
//! * all payload memory, PRP list memory and identify buffers, handed in
//!   as `DmaBuffer`s or `BusAddr`s per call.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. The caller may:
//!
//! * drive the `Controller` from one task at a time (its `async fn`s hold
//!   `&mut self` across awaits, so the type system enforces this);
//! * use each `IoQueuePair` from one context at a time: typically the CPU
//!   that owns it submits and its IRQ handler (or poll loop) reaps, with the
//!   caller's own exclusion between the two (a spinlock, disabled
//!   interrupts, or a single-threaded executor);
//! * use different `IoQueuePair`s from different CPUs concurrently with no
//!   coordination: they share no state and touch disjoint doorbells.
//!
//! Memory ordering is the driver's job: every doorbell write issues the
//! [`Fence::DmaWrite`](hw::Fence) Linux's `writel()` implies and every
//! completion read the `Fence::DmaRead` of its `dma_rmb()`. The caller only
//! implements the fences.
//!
//! ## Waiting
//!
//! Data-path methods ([`IoQueuePair::submit`](io::IoQueuePair::submit),
//! [`completions`](io::IoQueuePair::completions)) never wait. Control-path
//! methods are `async fn` and yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep); every wait is bounded by a
//! [`ctrl::Timeouts`] value taken from Linux
//! ([`Config::timeouts`](ctrl::Config::timeouts)) or derived from a device
//! register (`CAP.TO`, `CRTO`, Identify `RTD3E`).
//!
//! ## Lifecycle
//!
//! The stages every driver in this workspace shares, in NVMe's words:
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (reads `CAP`, `VS`, `CSTS`; writes nothing) | `nvme_pci_enable()` up to the first write |
//! | handoff | none (NVMe has no firmware handoff) | |
//! | reset | [`Controller::enable`] (disable, program the admin queue, enable, wait `RDY`) | `nvme_disable_ctrl()` + `nvme_pci_configure_admin_queue()` + `nvme_enable_ctrl()` |
//! | configure | [`identify_controller`](ctrl::Controller::identify_controller), [`set_io_queue_count`](ctrl::Controller::set_io_queue_count), [`configure_async_events`](ctrl::Controller::configure_async_events), [`create_io_queue_pair`](ctrl::Controller::create_io_queue_pair) | `nvme_init_identify()`, `nvme_setup_io_queues()`, `nvme_create_queue()` |
//! | start | implicit: a created queue pair is live | |
//! | stop | [`delete_io_queue_pair`](ctrl::Controller::delete_io_queue_pair), [`shutdown`](ctrl::Controller::shutdown) or [`disable`](ctrl::Controller::disable) | `nvme_delete_io_queues()`, `nvme_disable_ctrl(shutdown)` |
//! | recover | [`needs_reset`](ctrl::Controller::needs_reset), [`subsystem_reset`](ctrl::Controller::subsystem_reset), then `enable` again | `nvme_should_reset()`, `nvme_reset_work()` |
//!
//! ## Wiring it into a kernel
//!
//! What Linux `nvme_reset_work()` does, as the caller's sequence:
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci_config(&pci_config)         // quirks::pci_quirks; or for_pci(id)
//!   ctrl = Controller::new(bar0, admin_sq, admin_cq, cfg)?
//!   ctrl.enable(hal).await?                               // disable, program AQ, enable, wait RDY
//!   id   = ctrl.identify_controller(hal, &mut buf).await? // + identify-keyed quirks
//!   n    = ctrl.set_io_queue_count(hal, cpus).await?
//!   ctrl.configure_async_events(hal).await?               // enable AEN, post one AER
//!   for each pair: IoQueuePair::new(qid, sq, cq, ctrl.mmio_handle(), &ctrl.geometry())?
//!                  ctrl.create_io_queue_pair(hal, &mut pair, Some(vector)).await?
//!   ns   = ctrl.identify_namespace(hal, nsid, &mut buf).await?
//!
//! interrupt handler, MSI-X vector v of pair q (owns q):
//!   for Completion { cid, status, result } in q.completions(hal) { .. }   // drop rings the CQ doorbell
//! interrupt handler, admin vector 0:
//!   if let Some(event) = ctrl.poll_admin(hal) { .. }      // and wake the sleeping control future
//! shared / pin / MSI: q.has_completions() per queue (nvme_irq_check); io::mask_vector if needed
//!
//! data path (owner of a pair):
//!   cmd = prps.apply(ReadWrite::new(nsid, lba, nlb).read()?).with_cid(cid)
//!   q.submit(hal, &cmd)?                                  // 64-byte copy, fence, doorbell
//!
//! recovery: on CSTS.CFS or an I/O timeout (Timeouts::io), ctrl.needs_reset(),
//!   then q.reset() for every pair and back to ctrl.enable()
//! stop: ctrl.delete_io_queue_pair(hal, &mut q).await? for each, then ctrl.shutdown(hal).await?
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "nvme";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod io;
pub mod prp;
pub mod queue;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, Health, State, Timeouts};
pub use error::Error;
pub use io::{Completion, IoQueuePair, QueueGeometry};
pub use prp::{PageSize, Prps, Segment};
pub use quirks::{PciId, Quirks};
pub use wire::{Cqe, Sqe, Status};
