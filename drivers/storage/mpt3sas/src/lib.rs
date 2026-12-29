//! # halos-mpt3sas
//!
//! A pure, verified, `no_std` driver for LSI/Broadcom MPT Fusion SAS 2.0
//! and 3.0 host bus adapters (SAS2004/2008 through SAS3816/3916; MPI 2.0,
//! 2.5 and 2.6): the hardware knowledge of Linux `drivers/scsi/mpt3sas/`
//! without the kernel. The IOC state machine, the doorbell handshake, the
//! message unit and diagnostic resets, the request and reply descriptor
//! queues, the message layouts, configuration pages, SAS topology events,
//! task management and the reset ladder are Linux's, cited where used;
//! SCSI CDBs, LUNs and status come from `halos-scsi`.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | `MPI2_SYSTEM_INTERFACE_REGS` as a `hw::regs!` map (`MPI2`), the doorbell, diagnostic and interrupt fields, IOC states |
//! | [`wire`] | MPI 2.x messages: descriptors, IOC Facts/Port Facts/IOC Init, SCSI IO and task management, MPI and IEEE SGLs, config pages, events; usable alone |
//! | [`quirks`] | `mpt3sas_pci_table[]` as data with the MPI version class and per-id flags |
//! | [`queue`] | SMIDs, queue depths, buffer layout, ring indices: pure arithmetic |
//! | [`io`] | [`MessageUnit`]: the host memory of the message unit and the sync data path |
//! | [`ctrl`] | [`Controller`]: the async control path |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements the `hw` effect traits: [`Mmio`](hw::Mmio) over
//! the first memory BAR, [`DmaBuffer`](hw::DmaBuffer) over device-visible
//! memory, [`Barrier`](hw::Barrier) for the data path, and
//! [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the control path.
//!
//! * one [`Controller<M>`](ctrl::Controller): the register handle, the
//!   lifecycle state, IOC Facts and what else the IOC reported
//!   ([`ctrl::Detected`]). It owns no memory: before IOC Init everything
//!   goes through the doorbell handshake, after it through the message
//!   unit's slots.
//! * one [`MessageUnit<M, D>`](io::MessageUnit): two caller buffers
//!   (request frames + chain segments + sense buffers; reply frames +
//!   reply free queue + reply descriptor post queues), the SCSI IO tag set
//!   and the ring indices. The IOC addresses request frames by SMID from
//!   one base, so the frames of SCSI IO and of the control path's
//!   internal requests are one pool, owned here; the control path borrows
//!   the unit (`&mut`) for its requests. It moves between contexts as
//!   [`state`](io::MessageUnit::state) + [`into_buffers`](io::MessageUnit::into_buffers)
//!   and [`from_parts`](io::MessageUnit::from_parts) (indices only).
//! * an [`IrqHandle<M>`](ctrl::IrqHandle) for the interrupt context.
//! * payload memory, as `hw::Segment`s per command; page buffers per call.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Every mutation takes
//! `&mut self`. The controller is driven by one task; the message unit
//! from one context at a time (its submitter and its reply queue scans
//! share it under the caller's exclusion; with several MSI-X vectors the
//! caller serialises their scans); the interrupt handle from any context.
//! A control request (config page, task management, port enable) borrows
//! the unit for its duration and hands every completion it reaps that is
//! not its own to the caller's `done`; an embedder that cannot lend the
//! unit uses the sync pair ([`MessageUnit::submit_message`] and the
//! [`Completion::Reply`] its scans yield) instead.
//!
//! ## Waiting
//!
//! The data path ([`MessageUnit::submit`],
//! [`completions`](io::MessageUnit::completions)) never waits.
//! Control-path methods are `async fn` and yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep) inside a labelled [`hw::wait`]
//! bounded by [`ctrl::Timeouts`] (Linux's: 5 s per handshake step, 30 s
//! for IOC Init, 300 s for a diagnostic reset and for port enable, 15 s
//! per config page, 30 s per task management request).
//!
//! ## Interrupts
//!
//! [`IrqHandle::take_irq`](ctrl::IrqHandle::take_irq) reads
//! `HostInterruptStatus` and returns an [`Irq`]; a reply interrupt means
//! "scan the reply queue" (with MSI-X, the vector's queue), and the scan's
//! `ReplyPostHostIndex` write acknowledges it. The IOC's condition (FAULT,
//! COREDUMP, gone) is [`Controller::health`], which the caller looks at
//! every [`Timeouts::watchdog`](ctrl::Timeouts::watchdog) as Linux's
//! `_base_fault_reset_work()` does. A polling embedder scans the queues
//! without taking interrupts.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (reads the doorbell; writes nothing) | `mpt3sas_base_map_resources()` |
//! | handoff | [`make_ready`](ctrl::Controller::make_ready) (RESET waited out, MUR or diag reset as the state needs) | `mpt3sas_base_make_ioc_ready(SOFT_RESET)` |
//! | reset | [`diag_reset`](ctrl::Controller::diag_reset), [`message_unit_reset`](ctrl::Controller::message_unit_reset), [`hard_reset`](ctrl::Controller::hard_reset) | `_base_diag_reset()`, `_base_send_ioc_reset()`, `mpt3sas_base_hard_reset_handler()` |
//! | configure | [`ioc_facts`](ctrl::Controller::ioc_facts), [`port_facts`](ctrl::Controller::port_facts), [`init`](ctrl::Controller::init), [`event_notification`](ctrl::Controller::event_notification), [`ioc_page8`](ctrl::Controller::ioc_page8), [`sas_iounit_page0`](ctrl::Controller::sas_iounit_page0), [`sas_device_page0`](ctrl::Controller::sas_device_page0) | `_base_get_ioc_facts()`, `_base_get_port_facts()`, `_base_make_ioc_operational()`, `_base_static_config_pages()`, `_scsih_add_device()` |
//! | start | [`port_enable`](ctrl::Controller::port_enable) | `_base_send_port_enable()` |
//! | stop | [`stop`](ctrl::Controller::stop) | `mpt3sas_base_free_resources()` |
//! | recover | [`recover`](ctrl::Controller::recover) ([`next_escalation`](ctrl::next_escalation)), [`task_management`](ctrl::Controller::task_management) | `scsih_abort()`, `scsih_dev_reset()`, `scsih_target_reset()`, `scsih_host_reset()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?    // mpt3sas_pci_table row
//!   ctrl = Controller::new(bar0, cfg)?
//!   ctrl.make_ready(hal).await?                                // IOC to READY
//!   facts = ctrl.ioc_facts(hal).await?
//!   geo  = ctrl.geometry(Choice { slots, msix_vectors, chains })?
//!   mu   = MessageUnit::new(ctrl.mmio_handle(), requests, replies, &geo)?
//!   ctrl.init(hal, &mut mu, epoch_ms).await?                   // IOC Init, queues handed over
//!   ctrl.event_notification(hal, &mut mu, |c| events(c)).await?
//!   ctrl.ioc_page8(hal, &mut mu, &mut page, |c| events(c)).await?
//!   ctrl.port_enable(hal, &mut mu, |c| events(c)).await?       // discovery: topology events
//!   for each Event::topology().changes(): Added → ctrl.sas_device_page0(handle) → a target
//!
//! data path (owner of mu):
//!   smid = mu.submit(hal, &Request { dev_handle, lun, command, data: &segs, queue })?
//! interrupt / poll: for c in mu.completions(hal, queue) { Scsi(done) | Event(ev) | Reply(_) }
//! timeout (Timeouts::io): ctrl.recover(hal, &mut mu, Stuck { smid, dev_handle, lun }, done).await
//! watchdog (Timeouts::watchdog): match ctrl.health() { Fault | Coredump => ctrl.hard_reset(..) }
//! stop: ctrl.stop(hal).await; teardown: mu.into_buffers()
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "mpt3sas";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod io;
pub mod queue;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Config, Controller, Escalation, Health, Irq, IrqHandle, Recovery, Retries, State, Stuck,
    Timeouts,
};
pub use error::Error;
pub use io::{Completion, Event, MessageUnit, MuState, Reply, Request, ScsiDone, Slot};
pub use queue::{Choice, Geometry};
pub use quirks::{Board, MpiVersion, Quirks};
pub use wire::{IocStatus, Outcome};
