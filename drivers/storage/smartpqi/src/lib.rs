//! # halos-smartpqi
//!
//! A pure, verified, `no_std` driver for Microchip (Adaptec/Microsemi/
//! PMC-Sierra) SmartRAID and SmartHBA controllers that speak PQI, the
//! PCIe Queuing Interface: the hardware knowledge of Linux
//! `drivers/scsi/smartpqi/` (`smartpqi_init.c`, `smartpqi_sis.c`,
//! `smartpqi.h`), without the kernel. The SIS handshake into PQI mode,
//! the admin queue pair, operational inbound and outbound queues, RAID
//! path and AIO path IUs, BMIC/CISS discovery, the event queue, the
//! heartbeat and the LUN reset ladder are Linux's, cited where used; SCSI
//! CDBs, status and sense come from `halos-scsi`.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | BAR 0: the SIS registers and mailboxes, the PQI device registers (`hw::regs!` map `PQI`), their fields and constants |
//! | [`wire`] | SIS commands and the base struct, admin IUs and the device capability, RAID/AIO/TMF/event/vendor IUs and SG lists, error elements and the decisions on them, BMIC/CISS discovery, the configuration table; usable alone |
//! | [`queue`] | inbound (producer) and outbound (consumer) queue machinery and the memory layouts |
//! | [`quirks`] | `pqi_pci_id_table[]` as data |
//! | [`ctrl`] | the async control path: SIS, PQI mode, queue creation, synchronous requests, events, heartbeat, LUN reset, offline |
//! | [`io`] | the sync data path: a queue group's SCSI commands and completions, the error buffer |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements the `hw` effect traits: [`Mmio`](hw::Mmio) over
//! BAR 0, [`DmaBuffer`](hw::DmaBuffer) over device-visible memory,
//! [`Barrier`](hw::Barrier) for the data path, and
//! [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the control path.
//!
//! * one [`Controller<M, D>`](ctrl::Controller) (control context): the
//!   register handle and its own memory ([`ctrl::CONTROLLER_MEMORY`]
//!   bytes: the admin queue pair, the SIS base struct, a control queue
//!   group of its own and the event queue), the lifecycle state and what
//!   the firmware reported ([`ctrl::Detected`]).
//! * one [`IoQueue<M, D>`](io::IoQueue) per queue group (data context):
//!   its RAID and AIO inbound queues, its outbound queue, chain buffers
//!   and per-request records in its own memory, a block of request ids,
//!   a register handle. It moves between contexts as
//!   [`state`](io::IoQueue::state) + [`into_buffer`](io::IoQueue::into_buffer)
//!   and [`from_parts`](io::IoQueue::from_parts).
//! * one [`ErrorBuffer<E>`](io::ErrorBuffer): the firmware writes failed
//!   commands' details into it, indexed by request id. Every context
//!   reads it through a shared reference; nothing writes it but the
//!   firmware.
//! * an [`IrqHandle<M>`](ctrl::IrqHandle) for the interrupt context.
//! * payload memory, as `hw::Segment`s per command; discovery buffers per
//!   call.
//!
//! Linux sends its synchronous requests on queue group 0, shared with
//! I/O under a spinlock; here the controller owns a control group (one
//! inbound and one outbound queue, request ids `0..CONTROL_IDS`), so the
//! control path never touches a data queue's memory. A LUN reset takes
//! the queue it drains by argument, for its duration.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Every mutation takes
//! `&mut self`. The controller is driven by one task; each queue from one
//! context at a time (its submitter and its completion poller share it
//! under the caller's exclusion); the interrupt handle and the error
//! buffer from any context. Queues with different vectors run
//! concurrently with each other and with the control path: each has its
//! own inbound queues, outbound queue, index registers and ids.
//!
//! ## Waiting
//!
//! The data path ([`IoQueue::submit`](io::IoQueue::submit),
//! [`completions`](io::IoQueue::completions)) never waits. Control-path
//! methods are `async fn` and yield only through [`Sleep::sleep`](hw::Sleep::sleep)
//! inside a labelled [`hw::wait`] bounded by [`ctrl::Timeouts`]. The
//! control channel is a sync pair ([`submit_raid`](ctrl::Controller::submit_raid)
//! / [`submit_tmf`](ctrl::Controller::submit_tmf) and
//! [`poll_control`](ctrl::Controller::poll_control)); the heartbeat is a
//! sync check that returns when it is next due.
//!
//! ## Interrupts
//!
//! One MSI-X vector per queue group (`int_msg_num`); vector 0 also
//! carries the event queue and the control group. [`IrqHandle::take_irq`](ctrl::IrqHandle::take_irq)
//! says whether an interrupt is this controller's (under INTx it reads
//! `legacy_intx_status`); the owner reaps the vector's queue
//! ([`IoQueue::completions`](io::IoQueue::completions)) and, on vector 0,
//! the events ([`Controller::on_irq`](ctrl::Controller::on_irq)). The
//! firmware posts completions whatever the interrupt mode, so a polling
//! embedder needs no interrupt at all.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads the SIS status; writes nothing) | `pqi_pci_probe()` |
//! | handoff | [`handoff`](ctrl::Controller::handoff) (force SIS mode, firmware up, properties, capabilities), [`enter_pqi_mode`](ctrl::Controller::enter_pqi_mode) (base struct, PQI mode, admin queue pair) | `pqi_ctrl_init()`: `pqi_force_sis_mode()` … `pqi_create_admin_queues()` |
//! | reset | [`pqi_reset`](ctrl::Controller::pqi_reset), [`revert_to_sis`](ctrl::Controller::revert_to_sis) | `pqi_reset()`, `pqi_revert_to_sis_mode()` |
//! | configure | [`report_device_capability`](ctrl::Controller::report_device_capability), [`create_control_queues`](ctrl::Controller::create_control_queues), [`create_queue_group`](ctrl::Controller::create_queue_group), [`process_config_table`](ctrl::Controller::process_config_table), [`enable_events`](ctrl::Controller::enable_events) | `pqi_report_device_capability()`, `pqi_create_queues()`, `pqi_process_config_table()`, `pqi_enable_events()` |
//! | start | [`start`](ctrl::Controller::start) (interrupt mode, heartbeat baseline); discovery: [`report_luns`](ctrl::Controller::report_luns), [`identify_controller`](ctrl::Controller::identify_controller), [`identify_physical_device`](ctrl::Controller::identify_physical_device) | `pqi_change_irq_mode()`, `pqi_start_heartbeat_timer()`, `pqi_scan_scsi_devices()` |
//! | stop | [`shutdown`](ctrl::Controller::shutdown) (flush + PQI reset), [`delete_queue_group`](ctrl::Controller::delete_queue_group) | `pqi_shutdown()` |
//! | recover | [`reset_lun`](ctrl::Controller::reset_lun), [`abort`](ctrl::Controller::abort), [`heartbeat`](ctrl::Controller::heartbeat), [`take_offline`](ctrl::Controller::take_offline) | `pqi_device_reset()`, `pqi_eh_abort_handler()`, `pqi_heartbeat_timer_handler()`, `pqi_take_ctrl_offline()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config), bar0_len)?  // pqi_pci_id_table row
//!   ctrl = Controller::new(bar0, ctrl_mem, cfg)?                        // CONTROLLER_MEMORY bytes
//!   ctrl.handoff(hal).await?                                            // SIS mode, firmware up
//!   errs = ErrorBuffer::new(err_mem, n)?                                // n <= detected().max_outstanding
//!   ctrl.enter_pqi_mode(hal, &errs).await?                              // PQI mode, admin queues
//!   ctrl.report_device_capability(hal, &mut buf).await?
//!   ctrl.create_control_queues(hal).await?                              // event queue, control group
//!   ctrl.process_config_table(hal).await?                               // heartbeat, firmware features
//!   geo  = ctrl.geometry()
//!   q    = IoQueue::new(ctrl.mmio_handle(), q_mem, &geo, slots, chain_sgs, vector, first_id)?
//!   ctrl.create_queue_group(hal, &mut q).await?                         // one per vector
//!   hb   = ctrl.start(hal, 0).await?                                    // heartbeat due at hb.next
//!   ctrl.enable_events(hal, &errs, &mut buf).await?
//!   fmt  = ctrl.report_luns(hal, &errs, &mut buf, false).await?        // and physical: true
//!   for e in LunList::new(&DmaBytes(&buf), fmt).iter() { Device::from_entry(e) .. }
//!
//! data path (owner of q):
//!   tag = q.submit(hal, &Request::to(&device, lun, timeout_secs, command, &segs))?
//! interrupt (vector v): irq = handle.take_irq(); for c in q.completions(hal, &errs) { .. }
//!                       if v == 0 { s = ctrl.on_irq(hal, irq)?; if s.pending > 0 { ctrl.acknowledge_events(hal).await? } }
//!                       if let Some(r) = q.fault() { ctrl.take_offline(hal, r); q.abandon() }
//! timer (hb.next): match ctrl.heartbeat(hal, q.progress())? { Lockup(_) => q.abandon(), .. }
//! timeout: ctrl.abort(hal, &errs, &mut q, tag, |c| ..).await? / ctrl.reset_lun(..)
//! stop: ctrl.shutdown(hal, &errs, &mut buf, FlushEvent::Shutdown).await?
//! teardown: q.into_buffer(), errs.into_buffer(), ctrl.into_buffer()
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "smartpqi";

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
    Config, Controller, Escalation, EventSummary, FlushEvent, Heartbeat, Irq, IrqHandle, IrqMode,
    Recovery, Retries, State, Timeouts,
};
pub use error::Error;
pub use io::{Completion, ErrorBuffer, Geometry, IoQueue, Nexus, Path, QueueState, Request};
pub use quirks::Board;
pub use wire::{Host, Outcome};
