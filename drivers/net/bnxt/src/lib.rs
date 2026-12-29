//! # halos-bnxt
//!
//! A pure, verified, `no_std` host driver for Broadcom NetXtreme-C/E
//! NICs (BCM573xx, BCM574xx, BCM575xx Thor, BCM576xx Thor 2): the
//! hardware knowledge of Linux `drivers/net/ethernet/broadcom/bnxt/`
//! without the kernel. The NIC runs firmware; this crate is the host side
//! of the contract with it: the HWRM request/response channel, the
//! firmware's capability and resource queries, ring allocation, the
//! doorbell formats of every generation, the TX/RX descriptor and
//! completion rings, VNICs and L2 filters, async events and the error
//! recovery watchdog. Message layouts, the bring-up order, timeouts and
//! the recovery ladder come from Linux and are cited where used; nothing
//! of Linux's structure (`struct bnxt`, napi, the sp_task workqueue, the
//! HWRM context pool) is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | BAR0 (HWRM windows and triggers, GRC windows, health window) and BAR1 (doorbells) |
//! | [`wire`] | HWRM envelope and commands, BDs, completion/NQ entries, async events, doorbell values; usable alone |
//! | [`hwrm`] | the HWRM channel: sync submit / progress / finish |
//! | [`ctx`] | context memory for P5+ firmware (the backing store): sizing, page-table levels, the arena layout |
//! | [`ring`] | ring memory (page tables) and the device-written ring consumer |
//! | [`queue`] | the BD producer ring and the notification queue ([`Nq`]) |
//! | [`tx`] / [`rx`] | the data path: a TX queue and an RX queue, each with its completion ring |
//! | [`health`] | firmware health registers and the watchdog as a sync function returning an [`Escalation`] |
//! | [`ctrl`] | the async control path: [`Controller`], [`Config`], [`Timeouts`] |
//! | [`quirks`] | `bnxt_pci_tbl`, `board_info[]` and the chip-generation ladder |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0 and BAR1,
//! [`DmaBuffer`](hw::DmaBuffer) over device-visible memory,
//! [`Barrier`](hw::Barrier) for the data path and [`Sleep`](hw::Sleep) +
//! [`Diag`](hw::Diag) for the control path.
//!
//! * one [`Controller<M, D>`](ctrl::Controller): BAR0, the HWRM buffer
//!   (one 4 KiB page), the context memory the firmware keeps its QP, CQ,
//!   VNIC, statistics and TQM contexts in on P5 and later (one 4 KiB
//!   aligned arena, given with
//!   [`set_context_memory`](ctrl::Controller::set_context_memory) and given
//!   back by `into_parts`), the configuration, what the firmware reported
//!   and the lifecycle. Driven by one task.
//! * one [`Nq<M, D>`](queue::Nq) per MSI-X vector on P5 and later (a
//!   notification queue for that vector's completion rings), and one for
//!   async events on every chip; owned by whoever handles the vector.
//! * one [`TxQueue<M, D>`](tx::TxQueue) / [`RxQueue<M, D>`](rx::RxQueue)
//!   per queue: BD ring(s), completion ring, a BAR1 handle and the
//!   firmware's names. Each is the unit of exclusive access on the data
//!   path.
//! * [`Vnic`], [`L2Filter`], statistics
//!   context ids: plain numbers the caller keeps.
//! * a [`HealthMonitor`]: plain state for the
//!   caller's timer, reading BAR0.
//! * all frame buffers: posted as [`hw::Segment`]s; the driver never
//!   touches payload.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes
//! `&mut self`. Queues share nothing with each other or with the
//! controller once allocated (each stores only to its own doorbells), so
//! they run concurrently with any control operation. The HWRM channel
//! carries one command at a time; the controller's `&mut self` is that
//! exclusion.
//!
//! Memory ordering is the driver's: the HWRM trigger, every producer
//! doorbell and every completion-ring or NQ doorbell follow a
//! [`Fence::DmaWrite`](hw::Fence) (Linux `wmb()`, `writel()`,
//! `writeq()`); every response, completion and notification is read after
//! a [`Fence::DmaRead`](hw::Fence) that follows its valid-bit check
//! (Linux `dma_rmb()`), with `DmaBuffer::sync_for_*` around each access.
//!
//! ## Waiting
//!
//! Data-path methods never wait, format or take a `Duration`. The HWRM
//! channel is sync primitives ([`submit`](ctrl::Controller::submit),
//! [`poll_command`](ctrl::Controller::poll_command)) under the async
//! [`exec`](ctrl::Controller::exec); every wait is a labelled `hw::wait`
//! bounded by [`Timeouts`] (Linux's `DFLT_HWRM_CMD_TIMEOUT`, replaced by
//! the firmware's `def_req_timeout`).
//!
//! ## Interrupts
//!
//! bnxt has no interrupt cause register: a vector means "look at the ring
//! on this vector". So there is no `IrqHandle`. Before P5 a vector belongs
//! to one completion ring: its handler calls `reap`/`receive` on the
//! queue and `rearm`s it. On P5 and later a vector belongs to an NQ: its
//! handler drains [`Nq::poll`](queue::Nq::poll), routes each
//! [`Notice::Cq`](queue::Notice) to the queue whose handle it carries
//! (which reaps and re-arms its completion ring) and each
//! [`Notice::Event`](queue::Notice) to
//! [`Controller::on_event`](ctrl::Controller::on_event), then re-arms the
//! NQ.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (touches nothing) | `bnxt_init_board()` |
//! | handoff | [`enable`](ctrl::Controller::enable): VER_GET, FUNC_RESET, FUNC_QCAPS, QUEUE_QPORTCFG, FUNC_BACKING_STORE_QCAPS(_V2) + CFG(_V2) (P5+), FUNC_RESOURCE_QCAPS, ERROR_RECOVERY_QCFG, FUNC_DRV_RGTR, FUNC_QCFG | `bnxt_fw_init_one_p1()`, `_p2()`, `bnxt_alloc_ctx_mem()` |
//! | reset | FUNC_RESET inside `enable`; [`recover`](ctrl::Controller::recover) | `bnxt_hwrm_func_reset()`, `bnxt_reset_all()` |
//! | configure | [`reserve`](ctrl::Controller::reserve), [`alloc_stat_ctx`](ctrl::Controller::alloc_stat_ctx), [`alloc_nq`](ctrl::Controller::alloc_nq), [`set_async_event_ring`](ctrl::Controller::set_async_event_ring), [`alloc_tx`](ctrl::Controller::alloc_tx), [`alloc_rx`](ctrl::Controller::alloc_rx) | `bnxt_init_nic()`: `bnxt_hwrm_ring_alloc()`, `bnxt_hwrm_ring_grp_alloc()` |
//! | start | [`alloc_vnic`](ctrl::Controller::alloc_vnic), [`add_l2_filter`](ctrl::Controller::add_l2_filter), [`set_rx_mask`](ctrl::Controller::set_rx_mask), arm NQs and CQs, [`update_link`](ctrl::Controller::update_link) | `bnxt_init_chip()`, `bnxt_enable_int()` |
//! | stop | `free_l2_filter`, `free_vnic`, `free_rx`, `free_tx`, `free_nq`, `free_stat_ctx`, [`close`](ctrl::Controller::close) | `bnxt_shutdown_nic()`, `bnxt_hwrm_func_drv_unrgtr()` |
//! | recover | [`HealthMonitor::poll`](health::HealthMonitor::poll) or a `RESET_NOTIFY` → [`Escalation::Recover`](health::Escalation) → [`recover`](ctrl::Controller::recover) → enable and allocate again | `bnxt_fw_health_check()`, `bnxt_fw_reset_task()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?      // bnxt_pci_tbl
//!   ctrl = Controller::new(bar0, hwrm_page, cfg)?
//!   ctrl.set_context_memory(arena)?        // P5+: 4 KiB aligned; enable says if too small
//!   ctrl.enable(hal).await?                 // VER_GET .. backing store .. FUNC_QCFG
//!   health = ctrl.health_monitor()          // when the firmware does error recovery
//!   ctrl.reserve(hal, Resources { tx: 1, rx: 1, cp: 2, nq: 2, stat: 1, vnic: 1, .. }).await?
//!   ev   = Nq::new(buf, bar1.clone(), 6)?;  ctrl.alloc_nq(hal, &mut ev, 0).await?
//!   ctrl.set_async_event_ring(hal, &ev).await?
//!   nq   = Nq::new(buf, bar1.clone(), 8)?;  let nqid = ctrl.alloc_nq(hal, &mut nq, 1).await?  // P5+
//!   sc   = ctrl.alloc_stat_ctx(hal, stats.bus_addr(), len).await?
//!   ctrl.alloc_tx(hal, &mut tx, RingCfg { logical_id: 1, nq: Some(nqid), handle: TX, stat_ctx: sc, .. }).await?
//!   rx.post(buf)...                         // before or after: alloc_rx publishes them
//!   ctrl.alloc_rx(hal, &mut rx, RingCfg { logical_id: 2, nq: Some(nqid), handle: RX, .. }).await?
//!   vnic = ctrl.alloc_vnic(hal, &rx).await?
//!   ctrl.add_l2_filter(hal, vnic, ctrl.detected().mac()).await?
//!   ctrl.set_rx_mask(hal, vnic, rx_mask::BCAST).await?
//!   tx.rearm(hal); rx.rearm(hal); nq.arm(hal); ev.arm(hal); ctrl.update_link(hal).await?
//!
//! NQ vector:   while let Some(n) = nq.poll(hal) { match n {
//!                Cq { handle: TX, toggle } => { tx.note_toggle(toggle); while let Some(d) = tx.reap(hal) { free d.freed BDs } tx.rearm(hal) }
//!                Cq { handle: RX, toggle } => { rx.note_toggle(toggle); while let Some(r) = rx.receive(hal) { deliver, re-post } rx.ring(hal); rx.rearm(hal) }
//!                Event(e) => match ctrl.on_event(e) { QueryLink => ctrl.update_link(hal).await?, Watchdog{..} => health.arm(..), Escalate(x) => .. } } }
//!              nq.arm(hal)
//! transmit:    h = tx.transmit(hal, &segments, TxFlags { l4_csum: true, .. })?
//! health timer: match health.poll(&bar0, now).escalation {
//!                 Recover { min_wait, max_wait, .. } => stop queues, ctrl.recover(hal, primary, min_wait, max_wait).await?,
//!                                                     enable and allocate again,
//!                 Gone => detach, None => {} }
//! remove:      free_l2_filter, free_vnic, free_rx, free_tx, free_nq, free_stat_ctx, ctrl.close(hal).await?;
//!              let (bar0, hwrm_page, arena) = ctrl.into_parts(); tx/rx/nq.into_buffers()
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "bnxt";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod ctx;
pub mod error;
pub mod health;
pub mod hwrm;
pub mod queue;
pub mod quirks;
pub mod regs;
pub mod ring;
pub mod rx;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, L2Filter, Reaction, Resources, RingCfg, State, Timeouts, Vnic};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use health::{Cause, Escalation, HealthMonitor};
pub use queue::{Notice, Nq};
pub use rx::{Rx, RxAgg, RxIds, RxQueue, RxState};
pub use tx::{TxDone, TxError, TxFlags, TxHandle, TxIds, TxQueue, TxState};
