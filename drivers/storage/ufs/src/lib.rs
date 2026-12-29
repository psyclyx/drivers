//! # halos-ufs
//!
//! A `no_std` UFS host controller driver with standard UFSHCI, PCI,
//! Qualcomm QUniPro / QMP v3 and Samsung Exynos GS integrations.
//! The control path follows Linux `drivers/ufs/core/ufshcd.c`, `ufs-mcq.c`,
//! `drivers/ufs/host/ufshcd-pci.c` and the vendor host and M-PHY sources
//! cited alongside each sequence. The caller supplies memory, external
//! resource control and scheduling.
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
//! | [`irq`] | the interrupt context: [`IrqHandle::take_irq`] and the [`Irq`] it returns |
//! | [`platform`] | Host sequencing, link constraints, idle timer, external resource requests |
//! | [`qcom`] | QUniPro clocks, QMP v3 calibration, optional inline engine and power transitions |
//! | [`exynos`] | GS vendor HCI, UniPro, banked PCS, PMA and optional KDN descriptors |
//! | [`ctrl`] | the async control path: enable, UIC/DME, link startup, list start, NOP OUT, query requests, descriptors, `fDeviceInit`, power modes, task management |
//! | [`eh`] | error recording and `ufshcd_err_handler()` as an `async fn` that climbs the escalation ladder or, with [`Recovery::Manual`], takes one step and returns the next ([`Escalation`]) |
//! | [`quirks`] | `enum ufshcd_quirks`, `ufshcd_pci_tbl[]`, `ufs_fixups[]` as data |
//! | [`error`] | the error types |
//!
//! ## Who owns what
//!
//! The caller implements the `halos-hw` traits each value needs and no
//! more: [`Mmio`](hw::Mmio) over BAR 0, [`DmaBuffer`](hw::DmaBuffer) over
//! memory the controller can reach, [`Barrier`](hw::Barrier) for the data
//! path's fences, and [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the
//! control path's waits and diagnostics. Every mutable piece of driver
//! state is a value the caller owns:
//!
//! * one [`Controller<M, P>`](ctrl::Controller) with a register handle, platform state, the
//!   capabilities, the lifecycle and link state, the sticky error state,
//!   the power mode. Every control-path operation is a method on it; the
//!   ones that issue requests borrow the queue they issue on.
//! * the request path, either one [`TransferList<M, D>`](list::TransferList)
//!   (legacy: the UTRL, the command descriptors, tags `0..nutrs`) or one
//!   or more [`HwQueue<H>`](mcq::HwQueue)s (MCQ: an SQ, a CQ, command
//!   descriptors and a caller-chosen disjoint tag range each). The unit of
//!   exclusive access on the data path. The first tag of each is kept for
//!   device management (Linux's reserved tag).
//! * one [`DevCmdSlot<D>`](queue::DevCmdSlot): the device-management
//!   command descriptor (Linux's `devman_ucd`), where NOP OUT and query
//!   requests and their responses live.
//! * a short-lived [`maintenance::Maintenance`] borrow for device
//!   features. [`service::Slot`] owns separate DMA scratch for SCSI
//!   disk, power and RPMB operations.
//! * one [`TaskList<M, D>`](tmf::TaskList): the UTMRL.
//! * any number of [`IrqHandle<M>`](irq::IrqHandle)s: a register handle
//!   for interrupt context, no state.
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
//!   `&mut self` across awaits. The interrupt handler never needs it: it
//!   calls [`IrqHandle::take_irq`] (sync, no `hal`, no logging) and hands
//!   the [`Irq`] to the control task, which applies it with
//!   [`Controller::on_irq`] when it next holds the controller. A control
//!   operation polls the UIC bits of `IS` itself; `take_irq` leaves them
//!   for it ([`irq::CONTROL_PATH_BITS`]).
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
//! | attach | [`Controller::new`], [`Controller::new_qcom`], [`Controller::new_qcom_with_ice`] or [`Controller::new_exynos`] (read-only) | `ufshcd_hba_capabilities()`, `ufshcd_get_ufs_version()` |
//! | handoff | none (UFS has no firmware handoff) | |
//! | reset | [`Controller::enable`] (`HCE` 0→1, or DME_RESET/DME_ENABLE with `BROKEN_HCE`), [`Controller::link_startup`] | `ufshcd_hba_enable()`, `ufshcd_link_startup()` |
//! | configure | [`Controller::make_operational`] (UTRL/UTMRL bases, run-stop, MCQ queues and mode), [`init_device`](Controller::init_device) (NOP OUT, `fDeviceInit`, descriptors, gear up) | `ufshcd_make_hba_operational()`, `ufshcd_config_mcq()`, `ufshcd_device_init()` |
//! | start | implicit: the lists run after `make_operational`; [`Controller::bring_up`] does all of the above | `ufshcd_probe_hba()` |
//! | stop | [`Controller::stop`] (`HCE` = 0), [`hibern8_enter`](Controller::hibern8_enter), platform `power_off` | `ufshcd_hba_stop()`, `ufshcd_uic_hibern8_enter()` |
//! | recover | [`IrqHandle::take_irq`] + [`Controller::on_irq`] (interrupt side), [`err_handler`](Controller::err_handler) (abort, power mode restore, [`reset_and_restore`](Controller::reset_and_restore); one step per call with [`Recovery::Manual`]) | `ufshcd_intr()`, `ufshcd_check_errors()`, `ufshcd_err_handler()` |
//!
//! ## Platform resources
//!
//! The default [`platform::Standard`] requires only the HCI window.
//! [`Controller::new_qcom`] adds a QMP v3 window and a provider of
//! [`qcom::Action`]. [`Controller::new_qcom_with_ice`] also accepts an
//! [`qcom_ice::Engine`] and asks that provider to restore keys on each
//! reset. [`Controller::new_exynos`] adds [`exynos::Windows`] and a provider
//! of [`exynos::Action`]. Use [`TaskList::new_exynos`] to give the task
//! queue its own handle to the vendor nexus register.
//!
//! Implement [`platform::Resources`] with the caller's clock, reset,
//! power, coherent DMA and secure services. Keep the host's input clocks
//! live across startup and recovery. Both platforms use the legacy
//! transfer list, sized with [`Controller::list_config`]. Exclude new
//! submissions and reap outstanding requests before clock changes or
//! power removal. After platform `power_off`, retire the old lists or
//! call [`ctrl::Transport::on_stop`] before reusing them.
//!
//! [`pm::Session`] coordinates embedded runtime sleep and system power-down
//! with cache flushes, device maintenance and controller recovery.
//!
//! For inline encryption submit through [`TransferList::issue_kdn`] on
//! Exynos KDN or [`TransferList::issue_ice`] on Qualcomm ICE. Keep the
//! selected slot provisioned until the command completes. The ordinary
//! [`TransferList::issue`] always submits a cleartext command.
//!
//! ## Wiring it into a kernel
//!
//! What Linux `ufshcd_pci_probe()` → `ufshcd_init()` → `ufshcd_probe_hba()`
//! does, as the caller's sequence:
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?       // ufshcd_pci_tbl
//!   ctrl = Controller::new(bar0, cfg)?                             // CAP, MCQCAP, VER
//!   legacy: lc = ctrl.list_config(128)?; list = TransferList::new(lc, bar0, utrl, ucds)?
//!   MCQ:    for i: c = ctrl.mcq_queue_config(i, base_i, depth, 128)?; q[i] = HwQueue::new(c, bar0, sq, cq, ucds)?
//!   tasks = TaskList::new(ctrl.nutmrs(), ctrl.quirks(), bar0, utmrl)?
//!   dev   = ctrl.dev_cmd_slot(devman_ucd)?                          // DevCmdSlot::BYTES, 128-byte aligned
//!   irq   = ctrl.irq_handle()                                      // for the interrupt handler
//!   info  = ctrl.bring_up(hal, &mut list /* or &mut McqQueues { queues: &mut q } */, &mut dev, &mut tasks).await?
//!   unit  = ctrl.read_unit_desc(hal, &mut dev, &mut list, 0).await?  // LU0 geometry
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
//!   i = irq.take_irq()                                             // reads and acks IS; no hal, no logging
//!   if i.transfers_done(): drain completions; MCQ: q.ack_cq_events()
//!   if i.errors() or i.uic_event(): hand i to the control task and wake it
//!
//! control task:  if ctrl.on_irq(i) { ctrl.err_handler(hal, &mut list, &mut dev, &mut tasks, &mut |c| requeue_or_finish(c)).await }
//! query, sync:   q.submit_dev(b, &mut dev, &upiu, &[])?; later q.take_dev(b, &mut dev)  // what the async query methods wrap
//! power:         ctrl.hibern8_enter(hal).await? / hibern8_exit
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "ufs";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod eh;
pub mod error;
pub mod exynos;
pub mod irq;
pub mod list;
pub mod maintenance;
pub mod mcq;
pub mod platform;
pub mod pm;
pub mod qcom;
pub mod queue;
pub mod quirks;
pub mod regs;
pub mod service;
pub mod supplies;
pub mod tmf;
pub mod ucd;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Config, Controller, DeviceInfo, Idn, LinkState, McqQueues, Recovery, Retries, State, Timeouts,
    Transport,
};
pub use eh::{Escalation, Handled, Recovered};
pub use error::{Error, Fault, Invalid, IssueError, Result, Unsupported, Wait};
pub use hw::Segment;
pub use irq::{Irq, IrqHandle};
pub use list::{ListConfig, TransferList};
pub use mcq::{HwQueue, McqConfig};
pub use queue::{Completion, DevCmdSlot, Outcome, Queue, Tag, Tags};
pub use quirks::{Board, DevQuirks, PciId, PciKey, Quirks};
pub use tmf::{TaskList, utmrl_bytes};
