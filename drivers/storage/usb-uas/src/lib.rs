//! # pure-usb-uas
//!
//! A pure, `no_std`, allocation-free reimplementation of Linux's USB
//! Attached SCSI driver (`drivers/usb/storage/uas.c`, `uas-detect.h`,
//! `include/linux/usb/uas.h`, the `unusual_uas.h` table) over
//! [`usb::HostController`]. SCSI commands are `scsi` CDBs;
//! when UAS cannot be used the binding falls back to
//! [`usb::BulkOnly`] on altsetting 0, as Linux leaves the device to
//! `usb-storage`.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | Command, Task Management, Sense, Response, Read Ready and Write Ready IUs; the Pipe Usage descriptor; IU ids, TMF and response codes. Pure, usable alone. |
//! | [`detect`] | `uas_is_interface`, `uas_find_uas_alt_setting`, `uas_find_endpoints` (and the old fixed-order fallback), `uas_use_uas_driver` (ASMedia, Seagate, HIKSEMI rules, `IGNORE_UAS`, the streams requirement), [`detect::detect`]. |
//! | [`quirks`] | [`UasFlags`] (`US_FL_*` bits), `unusual_uas.h` (24 rows), the `uas_sdev_configure` hints. |
//! | [`tags`] | Per-command state ([`Cmd`]: [`CmdPhase`], [`DataPhase`], the pending-action list) in place of Linux's `cmdinfo->state` bits, the completion token, [`Finished`] with Linux's host byte. |
//! | [`uas`] | [`Uas`]: the data path (`submit`, `on_completion`, `poll`, `do_work`) and the control path (stream setup, `command`, task management, recovery, reset, disconnect, unbind), and [`bind`]. |
//! | [`ctrl`] | [`Config`] and [`Timeouts`] with Linux's values, [`Params`] (the flags resolved at attach). |
//! | [`error`] | [`Error`]: `hw::Error` with this crate's vocabulary. |
//!
//! ## Who owns what
//!
//! The caller owns everything and passes it by reference: the host
//! controller, the enumerated `usb::Device`, the parsed
//! configuration and the `current_alts` array `usb` keeps for
//! SET_INTERFACE, one [`Uas<N>`](Uas) per bound interface (its tag table
//! of `N` entries; plain data, `Clone`), and an IU buffer of
//! [`Uas::<N>::IOBUF_SIZE`](Uas::IOBUF_SIZE) bytes of DMA memory: one
//! 144-byte slot per tag (the Command IU and the status buffer the Sense
//! IU lands in) and one for task management. Command payload is the
//! caller's `Segment`; it never passes through here.
//!
//! Tags follow Linux: tag = stream ID, `1..=qdepth - 2` (capped by `N`),
//! lowest free first; the next tag carries task management IUs. Without
//! streams (USB 2) the depth is 32 and the status reads are a pool any
//! IU may land in, dispatched by the IU's tag, as Linux's status URBs
//! are context-free.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Linux serialises
//! `uas_dev_info` with a spinlock taken in `queuecommand`, the URB
//! completions and the work item; here every method takes `&mut self`
//! and the caller decides where the value lives (with the host, which
//! the data path also needs `&mut`).
//!
//! The transport has no interrupt registers of its own, so no
//! `IrqHandle`: the host controller's interrupt (its owner calls
//! `HostController::poll`) is what [`Uas::poll`] follows. Any `&mut HC`
//! is itself a `HostController`, so the binding borrows the host per call
//! and never owns it. A data path method takes `B: Barrier`; a control
//! path one `H: Sleep + Barrier + Diag`.
//!
//! ## Waiting
//!
//! The data path never waits. Control-path functions are `async fn`
//! whose only `Pending` comes from [`Sleep::sleep`](hw::Sleep::sleep);
//! every bound is a field of [`Timeouts`] in [`Config::timeouts`] with
//! Linux's value in [`Timeouts::LINUX`] (a `hw::Bound`: limit and poll
//! interval). Every wait is labelled ([`Wait`]) and reports
//! `hw::Event::Waited`; lifecycle changes ([`State`]) report
//! `hw::Event::Entered`.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`detect::detect`], [`Uas::new`] (touches nothing; resolves [`Params`]) | `uas_probe()` → `uas_use_uas_driver()` |
//! | handoff | — (no firmware ownership) | — |
//! | reset | [`Uas::prepare_reset`], the caller's port reset, [`Uas::post_reset`] | `uas_eh_host_reset_handler()`, `uas_pre_reset()`, `usb_reset_device()`, `uas_post_reset()` |
//! | configure | [`Uas::configure_endpoints`] (SET_INTERFACE, streams), or [`bind`] for detect + configure + Bulk-Only fallback | `uas_switch_interface()`, `uas_configure_endpoints()` |
//! | start | [`Uas::submit`] / [`Uas::poll`], or [`Uas::command`] | `uas_queuecommand()`, `uas_stat_cmplt()`, `uas_data_cmplt()` |
//! | stop | [`Uas::drain`], [`Uas::disconnect`], [`Uas::unbind`] | `uas_wait_for_pending_cmnds()`, `uas_disconnect()`, `uas_shutdown()` |
//! | recover | [`Uas::recover`], [`Uas::abort_task`], [`Uas::logical_unit_reset`], [`Uas::zap_pending`] | "cancel data transfers on error", `uas_eh_abort_handler()`, SCSI EH device reset, `uas_zap_pending()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! after usb::enumerate::configure(..) -> config (its raw() bytes hold the
//! Pipe Usage descriptors):
//!   match uas::bind::<_, _, 64, 8, 16>(&mut host, hal, &usb_cfg, &dev, &config, &mut alts,
//!                                     Config::for_device(&dev), (None, None)).await? {
//!     Bound::Uas(mut u)          => keep u and an iobuf of Uas::<64>::IOBUF_SIZE bytes
//!     Bound::BulkOnly(bo, _why)  => drive usb::BulkOnly as usual
//!   }
//!
//! block layer queue (data path, wherever the host lives):
//!   match u.submit(&mut host, hal, &mut iobuf, &Request::new(lun, &cmd, seg))? {
//!     Submitted::Queued(tag) => remember tag,
//!     Submitted::Done(f)     => complete now,
//!   }
//!   on host interrupt: u.poll(&mut host, hal, &mut iobuf, |f| complete(f.tag, f));
//!   if u.needs_recovery() { u.recover(..).await? }      // from a task
//!
//! errors: u.abort_task(.., tag, ..)  then  u.logical_unit_reset(..)
//!         then u.prepare_reset(..); port reset; u.post_reset(..)
//! unplug: u.disconnect(&mut host, hal, |f| complete(f.tag, f)).await
//! ```
//!
//! ## Not implemented
//!
//! CDBs longer than 16 bytes (Linux accepts up to 16 + 252); bidirectional
//! commands; suspend/resume (`uas_suspend` is `drain`); scatter-gather
//! beyond one segment per command; `usb_stor_adjust_quirks` (the caller's flags).
//! See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "usb-uas";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod detect;
pub mod error;
pub mod quirks;
pub mod tags;
pub mod uas;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Params, Timeouts};
pub use detect::{Decline, Detection, Pipes, UasInterface};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use quirks::{ScsiHints, UasFlags};
pub use tags::{Action, Cmd, CmdPhase, DataPhase, Finished, HostByte};
pub use uas::{Bound, Request, SLOT, State, Stats, Submitted, Uas, bind};
