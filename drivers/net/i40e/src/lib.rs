//! # halos-i40e
//!
//! A pure, verified, `no_std` driver for Intel's 40 GbE family (X710,
//! XL710, XXV710 and the X722 MAC): the hardware knowledge of Linux
//! `drivers/net/ethernet/intel/i40e/` without the kernel. Unlike the
//! register-programmed ixgbe, most of an i40e port is run by its
//! firmware: the driver talks to it through the Admin Queue (a command
//! ring and an event ring in host memory), lends it host memory for the
//! queue contexts (the Host Memory Cache), and asks it to configure the
//! switch. What stays register-level is the reset, the interrupt
//! plumbing, the queue enables and the LAN descriptor rings.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the register map: `Reg` consts, `bitfield!` types, Linux names, one `hw::regs!` map |
//! | [`wire`] | the Admin Queue commands (the descriptor is [`libie`]'s), MAC/VLAN filter and RSS commands, the packed HMC queue contexts, the LAN Tx/Rx descriptors; usable alone |
//! | [`adminq`] | [`AdminQueue`]: [`libie::cq::ControlQueue`] over the `PF_ATQ*`/`PF_ARQ*` registers with i40e's geometry; sync `submit`/`poll`, `next_event` |
//! | [`hmc`] | [`LanHmc`](hmc::LanHmc): the FPM layout, segment descriptors, context writes |
//! | [`nvm`] | shadow RAM reads (`GLNVM_SRCTL` or AQ), the NVM resource, the checksum |
//! | [`tx`] / [`rx`] | the data path: `hw::DescRing`s, head write-back, sync, `#[inline]` |
//! | [`irq`] | `ICR0` decoding, the queue cause lists, [`IrqHandle`] |
//! | [`ctrl`] | the async control path: [`Controller`], [`Config`], [`Timeouts`]; filters and promiscuous modes, RSS |
//! | [`quirks`] | `i40e_pci_tbl`, the MAC types, `i40e_set_hw_caps()` |
//! | [`error`] | the `hw::errors!` vocabulary |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0 and
//! [`DmaBuffer`](hw::DmaBuffer) over device-visible memory; every piece of
//! driver state is a value the caller owns:
//!
//! * one [`Controller<M, D>`](ctrl::Controller): the register handle, the
//!   [`AdminQueue<D>`] (two caller buffers: send ring + command buffer,
//!   receive ring + event buffers), the [`LanHmc<D>`](hmc::LanHmc) (the backing
//!   pages), the main VSI, the link and the run-time findings. Driven by
//!   one task (`async fn`s take `&mut self`); its Admin Queue primitives
//!   are sync for an embedder that drives commands itself.
//! * one [`TxQueue<M, D>`](tx::TxQueue) per transmit queue: descriptor
//!   memory plus the head write-back word, and a handle used only for its
//!   `QTX_TAIL`.
//! * one [`RxQueue<M, D>`](rx::RxQueue) per receive queue: descriptor memory
//!   and its `QRX_TAIL`.
//! * any number of [`IrqHandle<M>`](irq::IrqHandle)s: `take_irq` reads and
//!   acknowledges `ICR0` with no `hal`; the owner applies the result with
//!   [`Controller::on_irq`](ctrl::Controller::on_irq) and runs
//!   [`Controller::service`](ctrl::Controller::service).
//! * frame buffers: the caller maps them and hands in `BusAddr`s.
//! * the main VSI's filter list (`[Filter]`, Linux's `mac_filter_hash`):
//!   the caller's, pushed with [`Controller::sync_filters`](ctrl::Controller::sync_filters).
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes `&mut
//! self`. Queues share no state with the controller or each other and
//! touch disjoint registers; the controller's `configure_*_ring` read a
//! queue's geometry (`&`). The Admin Queue runs one command at a time
//! (Linux's `asq_mutex`): the borrow of the controller is the exclusion.
//!
//! Memory ordering is the driver's: every tail store (ATQ, ARQ, LAN
//! queues) follows a [`Fence::DmaWrite`](hw::Fence), as do the segment
//! descriptor writes after the backing pages are zeroed and the
//! `QTX_CTL`/`QRX_TAIL` stores after a queue context is written; every
//! write-back read (`ATQH`-confirmed descriptor, ARQ element, head
//! write-back, Rx `DD`) follows a `Fence::DmaRead`, with
//! `DmaBuffer::sync_for_*` around the accesses.
//!
//! ## Waiting
//!
//! Data-path methods never wait. Control methods are `async fn` yielding
//! only through [`Sleep::sleep`](hw::Sleep::sleep); every wait is a
//! labelled `hw::wait` or `wait::Paced` loop with a bound from
//! [`Timeouts::LINUX`]. The service task returns its next deadline.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (validates the AQ memory; touches nothing) | `i40e_probe()` to `ioremap` |
//! | handoff | none: firmware owns the port; the driver's claim is the PF reset and the Admin Queue | — |
//! | reset | [`reset`](ctrl::Controller::reset): `clear_hw`, PF reset (retried), recovery check, PF number | `i40e_clear_hw()`, `i40e_handle_resets()`, `i40e_init_shared_code()` |
//! | configure | [`init_adminq`](ctrl::Controller::init_adminq), [`discover`](ctrl::Controller::discover), [`read_mac_addr`](ctrl::Controller::read_mac_addr), [`init_hmc`](ctrl::Controller::init_hmc), [`setup_switch`](ctrl::Controller::setup_switch), [`configure_tx_ring`](ctrl::Controller::configure_tx_ring) / [`configure_rx_ring`](ctrl::Controller::configure_rx_ring) | `i40e_init_adminq()`, `i40e_get_capabilities()`, `i40e_init_lan_hmc()`, `i40e_configure_lan_hmc()`, `i40e_setup_pf_switch()`, `i40e_vsi_configure()` |
//! | start | [`up`](ctrl::Controller::up) (vectors, rings Rx then Tx, interrupts) | `i40e_up_complete()` |
//! | stop | [`down`](ctrl::Controller::down) | `i40e_down()` |
//! | recover | `Irq::reset`/`pf_reset_requested`, an AQ timeout or `Error::Gone` → [`shutdown`](ctrl::Controller::shutdown), then reset … up again | `i40e_reset_and_rebuild()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?
//!   ctrl = Controller::new(bar0, AqMemory { asq, asq_buf, arq, arq_bufs }, cfg)?
//!   ctrl.reset(hal).await?                          // PF reset
//!   ctrl.init_adminq(hal).await?                    // firmware version, caps
//!   ctrl.discover(hal).await?                       // queues, vectors, VSIs
//!   mac = ctrl.read_mac_addr(hal).await?
//!   ctrl.init_hmc(hal, alloc(ctrl.hmc_layout()?.fpm_size))?
//!   ctrl.setup_switch(hal).await?                   // main VSI, queue map, NVM filter gone, RSS, link
//!   filters = default_filters(MacAddr(mac))         // the caller's list: address, broadcast
//!   ctrl.sync_filters(hal, &mut filters, RxMode::default()).await?
//!
//! open (per queue pair q):
//!   tx = TxQueue::new(mem, bar0, q, 512, ctrl.max_ring())?
//!   rx = RxQueue::new(mem, bar0, q, 512, ctrl.max_ring(), cfg.rx_options())?
//!   ctrl.configure_tx_ring(hal, &tx)?; ctrl.configure_rx_ring(hal, &rx)?
//!   rx.refill(buffers); rx.ring_doorbell(hal)
//! then: ctrl.up(hal).await?; irq = ctrl.irq_handle()
//!
//! misc vector (0): ev = irq.take_irq(); if ctrl.on_irq(ev) { ctrl.service(hal).await? }; irq.rearm()
//! rx mode / address list changed: edit `filters` (Filter::new, Filter::remove); ctrl.sync_filters(hal, &mut filters, mode).await?
//! queue vector v: poll rx/tx of pair v - 1; irq.rearm_vector(v)
//! close: ctrl.down(hal).await; tx.reset(); rx.reset()
//! remove: ctrl.shutdown(hal).await; ctrl.into_buffers()
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it are
/// tagged with.
pub const DEVICE: &str = "i40e";

#[cfg(test)]
extern crate std;

pub mod adminq;
pub mod ctrl;
pub mod error;
pub mod hmc;
pub mod irq;
pub mod nvm;
pub mod quirks;
pub mod regs;
pub mod rx;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

#[cfg(test)]
mod testutil;

pub use adminq::AdminQueue;
pub use ctrl::{
    AqMemory, Config, Controller, DEFAULT_RSS_KEY, Detected, Filter, FilterMode, FilterState,
    FilterSync, LinkChange, Lut, MacAddr, Pending, RssInfo, RxMode, ServiceReport, State, Timeouts,
    Vsi, default_filters,
};
pub use error::{Error, Fault, Invalid, Result, Step, Unsupported, Wait};
pub use irq::{IntMode, Irq, IrqHandle};
pub use quirks::{BoardInfo, HwCaps, MacType};
pub use rx::{Rx, RxFrame, RxOptions, RxQueue};
pub use tx::{Offload, Segment, TxFlags, TxHandle, TxQueue};
pub use wire::cmd::{LinkSpeed, LinkStatus};
