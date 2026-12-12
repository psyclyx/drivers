//! # pure-megaraid-sas
//!
//! A pure, verified, `no_std` driver for LSI/Broadcom MegaRAID SAS
//! controllers that speak the MFI frame interface (1064R/PERC5 xscale,
//! 1078 ppc, gen2 2108/0079, skinny): the hardware knowledge of Linux
//! `drivers/scsi/megaraid/megaraid_sas_base.c`, without the kernel.
//! Register layouts, the firmware state machine and its doorbells, frame
//! formats, the polled command protocol, the reply queue, timeouts and
//! the reset ladder are Linux's, cited where used; SCSI CDBs and sense
//! come from `pure-scsi`.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the MFI register set (`hw::regs!` map `MEGASAS`), the firmware status word, doorbell and interrupt constants |
//! | [`wire`] | MFI frames, SGLs, frame counts, DCMD opcodes and the structures they return; usable alone |
//! | [`quirks`] | `megasas_pci_table[]` as data, and the four MFI instance templates as rows of a chip table |
//! | [`ctrl`] | the async control path: handoff, INIT, polled DCMDs, interrupts, reset and recovery |
//! | [`io`] | the sync data path: SCSI commands as frames, the reply queue |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements the `hw` effect traits: [`Mmio`](hw::Mmio) over
//! the first memory BAR, [`DmaBuffer`](hw::DmaBuffer) over device-visible
//! memory, [`Barrier`](hw::Barrier) for the data path, and
//! [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the control path.
//!
//! * one [`Controller<M, D>`](ctrl::Controller): the register handle, its
//!   own frame for polled commands (INIT and every DCMD), the lifecycle
//!   state and what the firmware reported ([`ctrl::Detected`]).
//! * one [`IoQueue<M, D>`](io::IoQueue): the command frames and sense
//!   buffers of its tags, the reply queue and its indices, a register
//!   handle for the queue port. MFI has one reply queue per controller,
//!   so there is one queue. It moves between contexts as
//!   [`state`](io::IoQueue::state) + [`into_buffers`](io::IoQueue::into_buffers)
//!   and [`from_parts`](io::IoQueue::from_parts) (indices only).
//! * an [`IrqHandle<M>`](ctrl::IrqHandle) for the interrupt context.
//! * payload memory, as `hw::Segment`s per command; DCMD buffers per call.
//!
//! The control path never touches the data path's frames: Linux runs
//! every MFI internal command polled, so the controller's frame needs no
//! reply queue. Only INIT (which tells the firmware where the reply
//! queue is, from [`IoQueue::reset`](io::IoQueue::reset)) and the reset
//! ladder (which drains and reposts the queue) take the queue, by
//! argument, for their duration.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Every mutation takes
//! `&mut self`. The controller is driven by one task; the queue from one
//! context at a time (its submitter and its completion poller share it
//! under the caller's exclusion); the interrupt handle from any context.
//! The queue port write is one register store, so the data path and a
//! polled control command may post concurrently.
//!
//! ## Waiting
//!
//! The data path ([`IoQueue::submit`](io::IoQueue::submit),
//! [`completions`](io::IoQueue::completions)) never waits. Control-path
//! methods are `async fn` and yield only through [`Sleep::sleep`](hw::Sleep::sleep)
//! inside a labelled [`hw::wait`] bounded by [`ctrl::Timeouts`]
//! (Linux's: 180 s per firmware state, 180 s per polled command, the
//! diagnostic reset's settles). Polled commands are a sync pair
//! ([`submit_dcmd`](ctrl::Controller::submit_dcmd) /
//! [`poll_dcmd`](ctrl::Controller::poll_dcmd)) under the
//! [`dcmd`](ctrl::Controller::dcmd) wrapper.
//!
//! ## Interrupts
//!
//! One line: [`IrqHandle::take_irq`](ctrl::IrqHandle::take_irq) reads and
//! acknowledges `outbound_intr_status` per chip (`clear_intr`) and
//! returns an [`Irq`]. A reply means "reap the queue"
//! ([`IoQueue::completions`](io::IoQueue::completions)); a firmware state
//! change goes to [`Controller::on_irq`](ctrl::Controller::on_irq), which
//! reports a FAULT as [`Health`]. The firmware posts to the
//! reply queue only with interrupts enabled
//! ([`start`](ctrl::Controller::start)), so a polling embedder enables
//! them too and acknowledges with `take_irq` (or leaves the line masked
//! at its interrupt controller).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads the firmware status; writes nothing) | `megasas_probe_one()` |
//! | handoff | [`make_ready`](ctrl::Controller::make_ready) (handshake / boot message / OPERATIONAL → READY doorbells) | `megasas_transition_to_ready()` in `megasas_init_fw()` |
//! | reset | [`adp_reset`](ctrl::Controller::adp_reset), [`adapter_reset`](ctrl::Controller::adapter_reset) | `megasas_adp_reset_gen2()`, `process_fw_state_change_wq()` |
//! | configure | [`init_firmware`](ctrl::Controller::init_firmware), [`ctrl_info`](ctrl::Controller::ctrl_info), [`pd_list`](ctrl::Controller::pd_list), [`ld_list`](ctrl::Controller::ld_list) | `megasas_issue_init_mfi()`, `megasas_get_ctrl_info()`, `megasas_get_device_list()` |
//! | start | [`start`](ctrl::Controller::start) (interrupts on) | `enable_intr` in `megasas_init_fw()` |
//! | stop | [`flush_cache`](ctrl::Controller::flush_cache), [`shutdown`](ctrl::Controller::shutdown) | `megasas_flush_cache()`, `megasas_shutdown_controller()` |
//! | recover | [`recover`](ctrl::Controller::recover) ([`next_escalation`](ctrl::next_escalation)), [`kill`](ctrl::Controller::kill) | `megasas_wait_for_outstanding()`, `megaraid_sas_kill_hba()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?   // megasas_pci_table row
//!   ctrl = Controller::new(bar, control_frame, cfg)?          // first memory BAR
//!   ctrl.make_ready(hal).await?                               // firmware to READY
//!   geo  = ctrl.geometry()                                    // fw cmds, SGEs, SGL format
//!   q    = IoQueue::new(ctrl.mmio_handle(), frames, reply, &geo, slots)?
//!   ctrl.init_firmware(hal, q.reset()).await?                 // MFI_CMD_INIT
//!   info = ctrl.ctrl_info(hal, &mut buf).await?
//!   ctrl.start(hal)?                                          // interrupts on
//!   pds  = ctrl.pd_list(hal, &mut buf).await?
//!   lds  = ctrl.ld_list(hal, &mut buf).await?                 // scan targets
//!
//! data path (owner of q):
//!   tag = q.submit(hal, &Request { target: Target::Logical(id), lun: 0, command, data: &segs })?
//! interrupt: irq = handle.take_irq(); if irq.reply() { for c in q.completions(hal) { .. } }
//!            if irq.fw_state_change() { match ctrl.on_irq(irq) { Health::Fault { .. } => recover } }
//! timeout (Timeouts::io): ctrl.recover(hal, &mut q, |c| ..).await
//! stop: ctrl.flush_cache(hal).await?; ctrl.shutdown(hal, MR_DCMD_CTRL_SHUTDOWN).await?
//! teardown: q.into_buffers(), ctrl.into_buffer()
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
pub mod io;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Config, Controller, Escalation, Health, Irq, IrqHandle, Recovery, Retries, State, Timeouts,
};
pub use error::Error;
pub use io::{Completion, Geometry, IoQueue, QueueState, Request, Target};
pub use quirks::{Board, Chip, Quirks};
pub use wire::{MfiStatus, Outcome};
