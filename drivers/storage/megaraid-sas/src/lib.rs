//! # halos-megaraid-sas
//!
//! A pure, verified, `no_std` driver for LSI/Broadcom MegaRAID SAS
//! controllers of every generation Linux's `megaraid_sas` drives: the MFI
//! frame interface (1064R/PERC5 xscale, 1078 ppc, gen2 2108/0079, skinny;
//! `megaraid_sas_base.c`) and the Fusion MPT interface (Thunderbolt,
//! Invader/Fury/Intruder/Cutlass, Ventura/Crusader/Harpoon/Tomcat, Aero;
//! `megaraid_sas_fusion.c`), without the kernel. Register layouts, the
//! firmware state machine and its doorbells, frame and descriptor
//! formats, the polled command protocol, the reply queues, timeouts and
//! the reset ladder are Linux's, cited where used; SCSI CDBs and sense
//! come from `halos-scsi`.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the register set (`hw::regs!` map `MEGASAS`, MFI and Fusion registers), the firmware status word, scratch pad 1, doorbell and interrupt constants |
//! | [`wire`] | MFI frames, SGLs, frame counts, DCMD opcodes and their structures ([`wire::frame`], [`wire::dcmd`]); Fusion request/reply descriptors, RAID SCSI I/O requests with RAID context v1/v2, IEEE SGLs, IOC INIT ([`wire::mpt`]); usable alone |
//! | [`quirks`] | `megasas_pci_table[]` as data, the four MFI instance templates and the Fusion template as rows of a chip table, one row per Fusion generation |
//! | [`transport`] | the [`Transport`] trait over the two command interfaces ([`Mfi`], [`Fusion`]) and the [`Queues`] trait the reset ladder drives |
//! | [`ctrl`] | the async control path, once for both transports: handoff, INIT, polled DCMDs, interrupts, reset and recovery |
//! | [`io`] | the MFI data path: SCSI commands as frames, the reply queue |
//! | [`fusion`] | the Fusion data path: request frames by SMID, one reply descriptor queue per MSI-X vector |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements the `hw` effect traits: [`Mmio`](hw::Mmio) over
//! the first memory BAR, [`DmaBuffer`](hw::DmaBuffer) over device-visible
//! memory, [`Barrier`](hw::Barrier) for the data path, and
//! [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the control path.
//!
//! * one [`Controller<X>`](ctrl::Controller) over a transport
//!   ([`Mfi`]: the register handle and one control frame; [`Fusion`]: the
//!   register handle, the request pool's head (SMID 0 is the pool base,
//!   SMID 1 the control path's pass-through frame) and a control buffer
//!   with the MFI frame, IOC INIT request and RDPQ array), the lifecycle
//!   state and what the firmware reported ([`ctrl::Detected`]).
//! * MFI: one [`IoQueue<M, D>`](io::IoQueue): the command frames and sense
//!   buffers of its tags, the reply queue and its indices, a register
//!   handle for the queue port. MFI has one reply queue per controller.
//! * Fusion: one [`FusionQueue<M, D>`](fusion::FusionQueue) per reply queue
//!   (MSI-X vector): a run of SMIDs whose request frames the caller places
//!   in the pool after the controller's head, a chain frame and sense
//!   buffer per SMID, the reply descriptor ring and its index. A request
//!   names the reply queue its completion goes to, so queues share
//!   nothing but the BAR and run in independent contexts.
//! * every queue moves between contexts as `state()` + `into_buffers()` and
//!   `from_parts()` (indices only).
//! * an [`IrqHandle<M>`](ctrl::IrqHandle) for the interrupt context.
//! * payload memory, as `hw::Segment`s per command; DCMD buffers per call.
//!
//! The control path never touches the data path's frames: Linux runs
//! every internal command polled, so the transport's own frame needs no
//! reply queue (Fusion's DCMD completions also land on reply queue 0 at the
//! control SMID, which that queue consumes and skips). Only INIT (which
//! tells the firmware where the reply queues are: [`IoQueue::reset`],
//! [`FusionQueues::reset`](fusion::FusionQueues::reset)) and the reset
//! ladder (which drains and resets the queues, through [`Queues`]) take the
//! queues, by argument, for their duration.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Every mutation takes
//! `&mut self`. The controller is driven by one task; each queue from one
//! context at a time (its submitter and its completion poller share it
//! under the caller's exclusion); the interrupt handle from any context.
//! A post (MFI queue port, Fusion request descriptor) is one register
//! store, so queues and a polled control command may post concurrently.
//!
//! ## Waiting
//!
//! The data path (`submit`, `completions`) never waits. Control-path
//! methods are `async fn` and yield only through [`Sleep::sleep`](hw::Sleep::sleep)
//! inside a labelled [`hw::wait`] bounded by [`ctrl::Timeouts`]
//! (Linux's: 180 s per firmware state, 180 s per polled command, the
//! diagnostic reset's settles, Fusion's 10 s doorbell). Polled commands
//! are a sync pair ([`submit_dcmd`](ctrl::Controller::submit_dcmd) /
//! [`poll_dcmd`](ctrl::Controller::poll_dcmd)) under the
//! [`dcmd`](ctrl::Controller::dcmd) wrapper.
//!
//! ## Interrupts
//!
//! MFI has one line: [`IrqHandle::take_irq`](ctrl::IrqHandle::take_irq)
//! reads and acknowledges `outbound_intr_status` per chip (`clear_intr`)
//! and returns an [`Irq`]. A reply means "reap the queue"; a firmware
//! state change goes to [`Controller::on_irq`](ctrl::Controller::on_irq),
//! which reports a FAULT as [`Health`]. The MFI firmware posts to the
//! reply queue only with interrupts enabled
//! ([`start`](ctrl::Controller::start)), so a polling embedder enables
//! them too and acknowledges with `take_irq`.
//!
//! Fusion has one MSI-X vector per reply queue: vector `i` means "reap
//! queue `i`", nothing to acknowledge (`take_irq` is for INTx only). Its
//! firmware raises no state-change interrupt; Linux's fault watchdog
//! polls [`Controller::health`](ctrl::Controller::health) every
//! [`Timeouts::fault_watchdog`](ctrl::Timeouts::fault_watchdog).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new), [`Controller::fusion`](ctrl::Controller::fusion) (read the firmware status; write nothing) | `megasas_probe_one()` |
//! | handoff | [`make_ready`](ctrl::Controller::make_ready) (handshake / boot message / OPERATIONAL → READY doorbells) | `megasas_transition_to_ready()` in `megasas_init_fw()` |
//! | reset | [`adp_reset`](ctrl::Controller::adp_reset), [`adapter_reset`](ctrl::Controller::adapter_reset) | `megasas_adp_reset_gen2()`, `megasas_adp_reset_fusion()`, `process_fw_state_change_wq()`, `megasas_reset_fusion()` |
//! | configure | [`init_firmware`](ctrl::Controller::init_firmware), [`ctrl_info`](ctrl::Controller::ctrl_info), [`pd_list`](ctrl::Controller::pd_list), [`ld_list`](ctrl::Controller::ld_list) | `megasas_issue_init_mfi()`, `megasas_ioc_init_fusion()`, `megasas_get_ctrl_info()`, `megasas_get_device_list()` |
//! | start | [`start`](ctrl::Controller::start) (interrupts on) | `enable_intr` in `megasas_init_fw()` |
//! | stop | [`flush_cache`](ctrl::Controller::flush_cache), [`shutdown`](ctrl::Controller::shutdown) | `megasas_flush_cache()`, `megasas_shutdown_controller()` |
//! | recover | [`recover`](ctrl::Controller::recover) ([`next_escalation`](ctrl::next_escalation)), [`kill`](ctrl::Controller::kill), [`health`](ctrl::Controller::health) | `megasas_wait_for_outstanding()`, `megasas_reset_fusion()`, `megaraid_sas_kill_hba()`, `megasas_fault_detect_work()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?   // megasas_pci_table row
//!   MFI (cfg.board.chip != Chip::Fusion):
//!     ctrl = Controller::new(bar, control_frame, cfg)?        // first memory BAR
//!     ctrl.make_ready(hal).await?                             // firmware to READY
//!     geo  = ctrl.geometry()                                  // fw cmds, SGEs, SGL format
//!     q    = IoQueue::new(ctrl.mmio_handle(), frames, reply, &geo, slots)?
//!     ctrl.init_firmware(hal, q.reset()).await?               // MFI_CMD_INIT
//!   Fusion:
//!     ctrl = Controller::fusion(bar, pool_head, control, cfg)?
//!     ctrl.make_ready(hal).await?
//!     geo  = ctrl.geometry().unwrap()                         // depth, queues, RDPQ, base
//!     for i in 0..n: qs[i] = FusionQueue::new(ctrl.mmio_handle(),
//!         frames_i /* at geo.frames_at(smid_i) */, sgl_i, reply_i, &geo,
//!         QueueShape { msix: i, slots, timeout_s })?
//!     all = FusionQueues::new(&mut qs, msix)
//!     ctrl.init_firmware(hal, all.reset()).await?             // IOC INIT
//!     all.set_atomic(ctrl.atomic_descriptors())               // Aero
//!   info = ctrl.ctrl_info(hal, &mut buf).await?
//!   ctrl.start(hal)?                                          // interrupts on
//!   pds  = ctrl.pd_list(hal, &mut buf).await?
//!   lds  = ctrl.ld_list(hal, &mut buf).await?                 // scan targets
//!
//! data path (owner of a queue):
//!   tag = q.submit(hal, &Request { target: Target::Logical(id), lun: 0, command, data: &segs })?
//! interrupt: MFI: irq = handle.take_irq(); if irq.reply() { for c in q.completions(hal) { .. } }
//!                 if irq.fw_state_change() { match ctrl.on_irq(irq) { Health::Fault { .. } => recover } }
//!            Fusion vector i: for c in qs[i].completions(hal) { .. }
//! watchdog (Fusion, Timeouts::fault_watchdog): if ctrl.health() is Fault => recover
//! timeout (Timeouts::io): ctrl.recover(hal, &mut q /* or FusionQueues */, |c| ..).await
//!   (Fusion hands every outstanding command back as Outcome::Requeue)
//! stop: ctrl.flush_cache(hal).await?; ctrl.shutdown(hal, MR_DCMD_CTRL_SHUTDOWN).await?
//! teardown: q.into_buffers(), ctrl.into_buffer() / ctrl.into_buffers()
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "megaraid-sas";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod fusion;
pub mod io;
pub mod quirks;
pub mod regs;
pub mod transport;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Config, Controller, Escalation, Health, Irq, IrqHandle, Recovery, Retries, State, Timeouts,
};
pub use error::Error;
pub use fusion::{FusionGeometry, FusionQueue, FusionQueues, QueueShape};
pub use io::{Completion, Geometry, IoQueue, QueueState, Request, Target};
pub use quirks::{Board, Chip, Quirks};
pub use transport::{Fusion, Mfi, Queues, Transport};
pub use wire::{MfiStatus, Outcome};
