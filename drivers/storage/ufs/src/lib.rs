//! # pure-ufs
//!
//! A pure, verified, `no_std` UFS host controller driver (UFSHCI 3.1 and
//! 4.x): the hardware knowledge of Linux `drivers/ufs/core/ufshcd.c`,
//! `ufs-mcq.c` and `drivers/ufs/host/ufshcd-pci.c`, without the kernel.
//! Every register layout, initialisation ordering, timeout, quirk and
//! recovery decision is taken from Linux (and JESD223 / JESD220) and cited
//! where it is used; nothing of Linux's structure (the SCSI midlayer,
//! blk-mq tags, `struct ufs_hba` and its workqueues, clock gating and
//! scaling, runtime PM) is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | UFSHCI register map: `Reg` consts and `bitfield!` types with Linux's names, MCQ configuration and runtime blocks |
//! | [`wire`] | UPIUs (big-endian), UTRD/PRDT/CQE/UTMRD (little-endian), UIC commands and UniPro attributes, query vocabulary and descriptors; usable alone |
//! | [`ucd`] | UTP command descriptors: the per-tag command UPIU / response UPIU / PRDT memory |
//! | [`queue`] | tags, [`Completion`], the SCSI [`Outcome`] of a completion, the [`Queue`] trait |
//! | [`list`] | the legacy single-doorbell data path ([`TransferList`]) |
//! | [`mcq`] | the multi-circular-queue data path ([`HwQueue`]) |
//! | [`tmf`] | the task management request list ([`TaskList`]) |
//! | [`ctrl`] | the async control path: enable, UIC/DME, link startup, list start, NOP OUT, query requests, descriptors, `fDeviceInit`, power modes, task management |
//! | [`eh`] | error recording and `ufshcd_err_handler()` as one `async fn` |
//! | [`quirks`] | `enum ufshcd_quirks`, `ufshcd_pci_tbl[]`, `ufs_fixups[]` as data |
//! | [`error`] | the error types |
//!
//! ## Who owns what
//!
//! The caller implements three traits from `pure-hw`: [`Mmio`](hw::Mmio)
//! over BAR 0, [`DmaBuffer`](hw::DmaBuffer) over memory the
//! controller can reach, and [`Hal`](hw::Hal) for the clock,
//! sleeping, barriers and logging. Every mutable piece of driver state is a
//! value the caller owns:
//!
//! * one [`Controller<M>`](ctrl::Controller): the register handle, the
//!   capabilities, the lifecycle and link state, the sticky error state,
//!   the power mode. Every control-path operation is a method on it; the
//!   ones that issue requests borrow the queue they issue on.
//! * the request path, either one [`TransferList<H>`](list::TransferList)
//!   (legacy: the UTRL, the command descriptors, tags `0..nutrs`) or one
//!   or more [`HwQueue<H>`](mcq::HwQueue)s (MCQ: an SQ, a CQ, command
//!   descriptors and a caller-chosen disjoint tag range each). The unit of
//!   exclusive access on the data path. The first tag of each is kept for
//!   device management (Linux's reserved tag).
//! * one [`TaskList<H>`](tmf::TaskList): the UTMRL.
//! * all payload memory, handed in as [`Segment`]s per command.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. The caller may:
//!
//! * use each `TransferList` or `HwQueue` from one context at a time
//!   (submit on the owning CPU, reap in its interrupt handler, with the
//!   caller's own exclusion between the two);
//! * use different `HwQueue`s from different CPUs with no coordination:
//!   they share no memory, no tags and no registers;
//! * drive the `Controller` from one task; its `async fn`s hold
//!   `&mut self` across awaits, so the type system keeps the interrupt
//!   handler's `check_errors` off it while a control operation runs (that
//!   operation polls `IS` itself).
//!
//! Memory ordering is the driver's job: every doorbell (`UTRLDBR`, `SQTP`,
//! `UTMRLDBR`) issues the [`Fence::DmaWrite`](hw::Fence) Linux's
//! `writel()` implies after the descriptors are published, and every
//! completion scan issues `Fence::DmaRead` after the doorbell / tail
//! observation. The caller only implements the fences.
//!
//! ## Waiting
//!
//! Data-path methods ([`TransferList::issue`], [`completions`](list::TransferList::completions),
//! [`HwQueue::issue`], [`HwQueue::completions`]) never wait. Control-path
//! methods are `async fn` and yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep); every wait is bounded by a
//! [`ctrl::Timeouts`] value whose `LINUX` constant holds Linux's numbers
//! (`UIC_CMD_TIMEOUT_DEFAULT`, `NOP_OUT_TIMEOUT`,
//! `QUERY_REQ_TIMEOUT_DEFAULT`, `FDEVICEINIT_COMPL_TIMEOUT`,
//! `TM_CMD_TIMEOUT`, `MCQ_POLL_US`, the HCE and clear bounds).
//!
//! ## Lifecycle
//!
//! The stages every driver in this workspace shares, in UFS's words:
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (reads `CAP`, `MCQCAP`, `VER`, `HCS`; writes nothing) | `ufshcd_hba_capabilities()`, `ufshcd_get_ufs_version()` |
//! | handoff | none (UFS has no firmware handoff) | |
//! | reset | [`Controller::enable`] (`HCE` 0→1, or DME_RESET/DME_ENABLE with `BROKEN_HCE`), [`Controller::link_startup`] | `ufshcd_hba_enable()`, `ufshcd_link_startup()` |
//! | configure | [`Controller::make_operational`] (UTRL/UTMRL bases, run-stop, MCQ queues and mode), [`init_device`](Controller::init_device) (NOP OUT, `fDeviceInit`, descriptors, gear up) | `ufshcd_make_hba_operational()`, `ufshcd_config_mcq()`, `ufshcd_device_init()` |
//! | start | implicit: the lists run after `make_operational`; [`Controller::bring_up`] does all of the above | `ufshcd_probe_hba()` |
//! | stop | [`Controller::stop`] (`HCE` = 0), [`hibern8_enter`](Controller::hibern8_enter) | `ufshcd_hba_stop()`, `ufshcd_uic_hibern8_enter()` |
//! | recover | [`Controller::check_errors`] (interrupt side), [`err_handler`](Controller::err_handler) (abort, power mode restore, [`reset_and_restore`](Controller::reset_and_restore)) | `ufshcd_check_errors()`, `ufshcd_err_handler()` |
//!
//! ## Wiring it into a kernel
//!
//! What Linux `ufshcd_pci_probe()` → `ufshcd_init()` → `ufshcd_probe_hba()`
//! does, as the caller's sequence:
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci_config(&pci_config)?                    // ufshcd_pci_tbl; or Config::for_pci(id)
//!   ctrl = Controller::new(bar0, cfg)?                             // CAP, MCQCAP, VER
//!   legacy: lc = ctrl.list_config(128)?; list = TransferList::new(lc, bar0, utrl, ucds)?
//!   MCQ:    for i: c = ctrl.mcq_queue_config(i, base_i, depth, 128)?; q[i] = HwQueue::new(c, bar0, sq, cq, ucds)?
//!   tasks = TaskList::new(ctrl.nutmrs(), ctrl.quirks(), bar0, utmrl)?
//!   info  = ctrl.bring_up(hal, &mut list /* or &mut McqQueues { queues: &mut q } */, &mut tasks).await?
//!   unit  = ctrl.read_unit_desc(hal, &mut list, 0).await?          // LU0 geometry
//!
//! data path (owner of a list or queue):
//!   tag = list.reserve()?                                          // never the device-management tag
//!   list.issue(hal, tag, lun, &scsi::Command::read10(..), false, &[Segment::new(addr, len)])?
//!   ...
//!   for c in list.completions(hal) {                               // one UTRLDBR (or CQTP) load
//!       match c.outcome(ctrl.quirks()) { Outcome::Status { status, sense, .. } => .., Requeue => .., Error => .. }
//!   }
//!
//! interrupt handler:
//!   is = ctrl.irq_status(); ctrl.ack(is)
//!   if is & UTRCS / CQES: drain completions; MCQ: q.ack_cq_events()
//!   if is & UFSHCD_ERROR_MASK && ctrl.check_errors(is): wake the control task
//!
//! control task:  ctrl.err_handler(hal, &mut list, &mut tasks, &mut |c| requeue_or_finish(c)).await
//! power:         ctrl.hibern8_enter(hal).await? / hibern8_exit
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "ufs";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod eh;
pub mod error;
pub mod list;
pub mod mcq;
pub mod queue;
pub mod quirks;
pub mod regs;
pub mod tmf;
pub mod ucd;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Config, Controller, DeviceInfo, Idn, LinkState, McqQueues, State, Timeouts, Transport,
};
pub use error::{Error, Invalid, IssueError, Unsupported, Wait};
pub use hw::Segment;
pub use list::{ListConfig, TransferList};
pub use mcq::{HwQueue, McqConfig};
pub use queue::{Completion, Outcome, Queue, Tag, TagSet};
pub use quirks::{Board, DevQuirks, PciId, Quirks};
pub use tmf::TaskList;
