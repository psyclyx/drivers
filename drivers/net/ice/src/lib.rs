//! # halos-ice
//!
//! A pure, verified, `no_std` driver for Intel's E800 Ethernet family
//! (E810, E822/E823, E825, E830/E835): the hardware knowledge of Linux
//! `drivers/net/ethernet/intel/ice/` without the kernel. The E800 is a
//! firmware device: almost everything (VSIs, the switch, the Tx
//! scheduler, queue creation, the packet-processing pipeline loaded from
//! a DDP package) is an admin queue command. The host side is this
//! crate: the control queues, the commands and their buffers as pure
//! codecs, the DDP package parser and download order, the scheduler
//! arithmetic, the packed queue contexts, the LAN rings, interrupts and
//! link events, double VLAN mode, RSS and PHY configuration.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | BAR0 registers with Linux's names, one `hw::regs!` map, the control queue register sets |
//! | [`wire`] | every command buffer (the AQ descriptor and control queue are [`libie`]'s), capabilities, the DDP package, scheduler elements, packed queue contexts, VSI context and switch rules, link status, LAN descriptors; usable alone |
//! | [`cq`] | [`ControlQueue`]: [`libie::cq::ControlQueue`] in this crate's errors, the admin queue and mailbox geometries |
//! | [`ctrl`] | [`Controller`]: reset, discovery, package, VSI, queues, interrupts, link events |
//! | [`tx`] / [`rx`] | the data path |
//! | [`irq`] | [`IrqHandle`] (`PFINT_OICR`), interrupt routing values |
//! | [`quirks`] | `ice_pci_tbl`, MAC generations, features |
//! | [`error`] | the `hw::errors!` vocabulary |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0 and
//! [`DmaBuffer`](hw::DmaBuffer) over device-visible memory, plus the
//! clock/sleep/barrier/diagnostics traits of `halos-hw`. Values:
//!
//! * one [`Controller<M, D>`](ctrl::Controller): the register handle, the
//!   admin [`ControlQueue<D>`] (two caller buffers: ring + command
//!   buffer, ring + event buffers), the lifecycle state, what discovery
//!   found ([`Detected`]) and the PF [`Vsi`](ctrl::Vsi). Driven by one
//!   task (`async fn`s take `&mut self`).
//! * the mailbox, if the caller wants one: a second [`ControlQueue`] over
//!   [`regs::MAILBOXQ`], started with the controller's register handle,
//!   owned wherever VF messages are handled.
//! * one [`TxQueue<M, D>`](tx::TxQueue) / [`RxQueue<M, D>`](rx::RxQueue)
//!   per ring: descriptor memory and a register handle used only for its
//!   doorbell; the Tx queue also carries the scheduler node firmware gave
//!   it.
//! * any number of [`IrqHandle<M>`]s: `take_irq` reads `PFINT_OICR` with
//!   no `hal`; the owner applies the result with
//!   [`Controller::on_irq`](ctrl::Controller::on_irq).
//! * the DDP package: the caller's bytes, borrowed for the download.
//! * frame buffers: the caller's, as [`hw::Segment`]s and `BusAddr`s.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. The admin queue takes one
//! command at a time (Linux's `sq_lock` held across `ice_sq_done()`), so
//! the controller's `&mut self` is the exclusion; an IPC embedder uses
//! [`Controller::submit_command`](ctrl::Controller::submit_command) /
//! [`poll_command`](ctrl::Controller::poll_command) and never holds a
//! future. Queues share no state with each other or the controller and
//! touch disjoint registers; the controller's queue methods take them by
//! reference. Queues move between contexts as buffer + [`tx::QueueState`].
//!
//! Memory ordering is the driver's: every doorbell (`ATQT`, `ARQT`,
//! `QTX_COMM_DBELL`, `QRX_TAIL`) and queue/context enable follows a
//! `Fence::DmaWrite`; every read of device-written memory (a completed
//! command, an event, a done Tx descriptor, an Rx write-back) follows a
//! `Fence::DmaRead`, with `sync_for_*` around the accesses.
//!
//! ## Waiting
//!
//! Data-path methods never wait, format or take a `Duration`. Control
//! methods are `async fn` yielding only through `Sleep::sleep`; every
//! wait is a labelled `hw::wait` (or `wait::Paced` around an awaited
//! command) with a bound from [`Timeouts::LINUX`]. Link and other events
//! are consumed by the sync [`Controller::service`](ctrl::Controller::service).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `PF_FUNC_RID`) | `ice_probe()` → `ice_set_mac_type()` |
//! | reset | [`reset`](ctrl::Controller::reset): PF reset, admin queue (retry ladder), version, clear PF config | `ice_init_hw()` first half |
//! | configure | [`discover`](ctrl::Controller::discover), [`load_package`](ctrl::Controller::load_package) (with the VLAN mode), [`add_vsi`](ctrl::Controller::add_vsi) (with RSS) | `ice_init_hw()` rest, `ice_init_ddp_config()` and `ice_set_vlan_mode()`, `ice_vsi_setup()` and `ice_vsi_cfg_rss_lut_key()` |
//! | start | [`start_tx_queue`](ctrl::Controller::start_tx_queue), [`configure_rx_queue`](ctrl::Controller::configure_rx_queue) + [`enable_rx_queue`](ctrl::Controller::enable_rx_queue), [`enable_misc_irq`](ctrl::Controller::enable_misc_irq), [`map_queue_irq`](ctrl::Controller::map_queue_irq), [`enable_link_events`](ctrl::Controller::enable_link_events), [`configure_link`](ctrl::Controller::configure_link) | `ice_vsi_open()`, `ice_req_irq_msix_misc()`, `ice_init_link_events()`, `ice_init_link()` / `ice_open_internal()` |
//! | stop | [`set_link`](ctrl::Controller::set_link)`(false)`, [`stop_tx_queue`](ctrl::Controller::stop_tx_queue), [`disable_rx_queue`](ctrl::Controller::disable_rx_queue), [`shutdown`](ctrl::Controller::shutdown) | `ice_vsi_close()`, `ice_deinit_hw()` |
//! | handoff | none: firmware owns the device; Clear PF Configuration takes over from a previous driver | `ice_clear_pf_cfg()` |
//! | recover | a reset warning ([`IrqEvents::reset`](irq::IrqEvents)) or `Error::Gone`: [`global_reset`](ctrl::Controller::global_reset) if asked, then `reset` and configure again | `ice_do_reset()`, `ice_rebuild()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?
//!   aq   = ControlQueue::new(ADMINQ, sq_mem, rq_mem, cq::ADMIN)?
//!   ctrl = Controller::new(bar0, aq, cfg)?                  // reads PF_FUNC_RID only
//!   ctrl.reset(hal).await?                                  // PF reset, admin queue up
//!   ctrl.discover(hal).await?                               // caps, switch, scheduler, MAC
//!   ctrl.load_package(hal, ice_pkg_bytes).await?            // DDP, then the VLAN mode
//!   ctrl.add_vsi(hal, 0, queues).await?                     // VSI, scheduler branch, filters, RSS
//! open (per queue pair i on vector v):
//!   tx = TxQueue::new(mem, ctrl.mmio_handle(), i, 256, ctrl.max_ring())?
//!   ctrl.start_tx_queue(hal, &mut tx).await?
//!   rx = RxQueue::new(mem, ctrl.mmio_handle(), i, 2048, ctrl.max_ring(), RxOptions::default())?
//!   ctrl.configure_rx_queue(hal, &rx)?; rx.refill(bufs); rx.ring_doorbell(hal)
//!   ctrl.enable_rx_queue(hal, i).await?
//!   ctrl.map_queue_irq(i, i, v)?
//!   ctrl.enable_misc_irq(0)?; ctrl.enable_link_events(hal).await?
//!   ctrl.configure_link(hal, true).await?                   // PHY caps → Set PHY Config (link enabled)
//! misc interrupt:
//!   irq = handle.take_irq()                                 // no hal
//!   (owner) ev = ctrl.on_irq(irq); if ev.control_queues { ctrl.service(hal)? } handle.rearm()
//! queue interrupt: poll rx/tx; handle.rearm_vector(v)
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events carry.
pub const DEVICE: &str = "ice";

#[cfg(test)]
extern crate std;

pub mod cq;
pub mod ctrl;
pub mod error;
pub mod irq;
pub mod quirks;
pub mod regs;
pub mod rx;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;
#[cfg(test)]
mod testbar;

pub use cq::ControlQueue;
pub use ctrl::{Config, Controller, Detected, LinkEvent, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use hw::{PciId, PciKey};
pub use irq::{Irq, IrqEvents, IrqHandle};
pub use quirks::{Board, Features, MacInfo, MacType};
