//! # halos-ixgbe
//!
//! A pure, verified, `no_std` driver for Intel's ixgbe 10 GbE family
//! (82599, X540, X550, and the X550EM_x/X550EM_a SoC MACs): the hardware
//! knowledge of Linux `drivers/net/ethernet/intel/ixgbe/` without the
//! kernel. The per-generation reset variants, the `SW_FW_SYNC` semaphore
//! protocols, NVM access through `EERD` or the firmware host interface
//! and the three NVM checksums, SFP+ module identification over the
//! bit-banged I2C bus and the 82599 module init sequence, the `AUTOC`
//! link machine, the X540/X550 clause-45 PHY link setup, the advanced
//! descriptors with checksum and TSO offload, multiple queues with RSS
//! (128- and 512-entry redirection tables), the MSI-X `IVAR` layout and
//! every timeout come from Linux and are cited where used; nothing of
//! Linux's structure (napi, `netdev_ops`, `sk_buff`, `dma_map_*`, the
//! service task's flag word, `struct ixgbe_hw`'s operation tables) is.
//!
//! ixgbe is the 10 GbE sibling of igb: the same descriptor layout, the
//! same `EERD` word protocol, the same filter encodings, which this crate
//! takes from `intel_eth`; the rest is its own (see the README).
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | register map: `Reg` consts and `bitfield!` types, Linux names, one `hw::regs!` map |
//! | [`wire`] | descriptors (`intel_eth`'s Tx codec, ixgbe's Rx status), the SFP+ identification codec, host-interface commands; usable alone |
//! | [`tx`] / [`rx`] | the data path: `hw::DescRing`s, sync, `#[inline]` |
//! | [`irq`] | `EICR` decoding, `IVAR` placement, `EIMS` masks, [`IrqHandle`] |
//! | [`rss`] | key, 128/512-entry redirection table, `MRQC` |
//! | [`mac`] | receive address, multicast and VLAN filters |
//! | [`link`] | link speeds, the `LINKS` decode, the 82599 `AUTOC` machine |
//! | [`phy`] | the clause-45 copper PHY and the SFP+ module |
//! | [`mdio`] / [`i2c`] | the two management buses (`MSCA`/`MSRWD`; bit-banged `I2CCTL`) |
//! | [`nvm`] | `EERD` and host-interface reads, the checksum walk, NVM tables |
//! | [`sem`] | `SWSM`/`GSSR`/`SW_FW_SYNC` semaphores |
//! | [`stats`] | the counters, read through `intel_eth::reads!` tables |
//! | [`ctx`] | the borrowed register/clock/row context sequences run in |
//! | [`ctrl`] | the async control path: [`Controller`], [`Config`], [`Timeouts`] |
//! | [`quirks`] | `ixgbe_pci_tbl`, the per-generation [`MacInfo`] rows, `IXGBE_FLAG_*` |
//! | [`error`] | the `hw::errors!` vocabulary |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0,
//! [`DmaBuffer`](hw::DmaBuffer) over device-visible memory, and the
//! clock/sleep/barrier/diagnostics traits of `halos-hw`; each value asks
//! for only what it touches. Every mutable piece of driver state is a
//! value the caller owns:
//!
//! * one [`Controller<M>`](ctrl::Controller): the register handle, the
//!   [`Semaphore`](sem::Semaphore), [`Nvm`](nvm::Nvm), [`Phy`](phy::Phy)
//!   (with the SFP module) and [`Mac`](mac::Mac) components, the 82599
//!   `AUTOC` state, link, service-task and statistics state. Driven by one
//!   task (`async fn`s take `&mut self`).
//! * one [`TxQueue<M, D>`](tx::TxQueue) per transmit queue (up to 128):
//!   descriptor memory and a register handle used only for its `TDT`.
//! * one [`RxQueue<M, D>`](rx::RxQueue) per receive queue: descriptor
//!   memory and its `RDT`.
//! * any number of [`IrqHandle<M>`](irq::IrqHandle)s: a register handle,
//!   the interrupt mode and the MAC; `take_irq` reads and acknowledges
//!   with no `hal` and none of the controller's state; the owner applies
//!   the result with [`Controller::on_irq`](ctrl::Controller::on_irq).
//! * all frame buffers: the caller maps them and hands in `BusAddr`s
//!   ([`hw::Segment`], [`RxQueue::refill`](rx::RxQueue::refill)); the
//!   driver never reads or writes payload.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes `&mut
//! self`. Queues share no state with each other or the controller and
//! touch disjoint registers (their own `TDT`/`RDT`); the controller's
//! `configure_*_ring` take the queue `&mut`. Queues move between contexts
//! as their buffer plus a [`QueueState`].
//!
//! Memory ordering is the driver's: every `TDT`/`RDT` store follows a
//! [`Fence::DmaWrite`](hw::Fence), as does every queue enable after the
//! ring was zeroed; every descriptor read after `DD` follows a
//! `Fence::DmaRead`, with `DmaBuffer::sync_for_*` around the accesses.
//!
//! ## Waiting
//!
//! Data-path methods never wait, format or take a `Duration`. Control
//! methods are `async fn` yielding only through
//! [`Sleep::sleep`](hw::Sleep::sleep); every wait is a labelled
//! `hw::wait` with a bound from [`Timeouts::LINUX`]. The service task is
//! [`Controller::watchdog`](ctrl::Controller::watchdog), which returns its
//! next deadline instead of sleeping.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `STATUS`, `EEC`, `FACTPS`; writes nothing) | `ixgbe_probe()` up to `get_invariants` |
//! | handoff | [`get_hw_control`](ctrl::Controller::get_hw_control) / [`release_hw_control`](ctrl::Controller::release_hw_control) (`CTRL_EXT.DRV_LOAD`) | `ixgbe_get_hw_control()` / `ixgbe_release_hw_control()` |
//! | reset | [`reset`](ctrl::Controller::reset): the MAC's `reset_hw` row, `start_hw`, the default filter | `ixgbe_reset()` → `init_hw` |
//! | configure | [`configure`](ctrl::Controller::configure) (packet buffers, filters, Tx/Rx units, RSS, rings) | `ixgbe_configure()` |
//! | start | [`up`](ctrl::Controller::up) (`GPIE`, `IVAR`, link configuration, interrupts) | `ixgbe_up_complete()` |
//! | stop | [`down`](ctrl::Controller::down) | `ixgbe_down()` |
//! | recover | `IrqEvents::reset_required` (ECC), a Tx hang, `Error::Gone` → down, reset, configure, up | `ixgbe_reset_subtask()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?     // None: not ours (or an 82598)
//!   ctrl = Controller::new(bar0, cfg)?                          // reads STATUS/EEC/FACTPS only
//!   ctrl.reset(hal).await?                                      // reset_hw + start_hw; SFP identified
//!   ctrl.validate_nvm_checksum(hal).await?
//!   mac  = ctrl.read_mac_addr(hal)?
//!
//! open:
//!   tx = TxQueue::new(mem, ctrl.mmio_handle(), 0, 512, ctrl.max_ring())?
//!   rx = RxQueue::new(mem, ctrl.mmio_handle(), 0, 512, ctrl.max_ring(), ctrl.rx_options())?
//!   ctrl.configure(hal, &mut tx, &mut rx, RxMode { vlan_filter: true, .. }).await?
//!   rx.refill(buffers); rx.ring_doorbell(hal)
//!   ctrl.up(hal).await?                                         // vectors, link setup, interrupts
//!   irq = ctrl.irq_handle()
//!
//! interrupt (MSI-X "other" vector, or legacy/MSI):
//!   ev = irq.take_irq()                                         // no hal, no controller
//!   (owner) if ctrl.on_irq(ev) { run the watchdog now }   irq.rearm_other(ctrl.lsc_armed())
//! queue vector: poll rx/tx; irq.rearm_queues(1 << vector)
//!
//! watchdog (at the deadline it returns):
//!   (ev, next) = ctrl.watchdog(hal).await?                     // SFP detection, link
//!
//! close: ctrl.down(hal).await; ctrl.reset(hal).await; tx.reset(); rx.reset(); ctrl.release_hw_control()
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it are
/// tagged with.
pub const DEVICE: &str = "ixgbe";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod ctx;
pub mod error;
pub mod i2c;
pub mod irq;
pub mod link;
pub mod mac;
pub mod mdio;
pub mod nvm;
pub mod phy;
pub mod quirks;
pub mod regs;
pub mod rss;
pub mod rx;
pub mod sem;
pub mod stats;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Config, Controller, Detected, LinkEvent, LinkState, Retries, RxMode, State, Timeouts,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use hw::{PciId, PciKey};
pub use irq::{IntMode, IrqEvents, IrqHandle};
pub use link::LinkSpeeds;
pub use quirks::{BoardInfo, LinkKind, MacInfo, MacType, MediaType, Quirks};
pub use rx::{Rx, RxDrop, RxFrame, RxOptions, RxQueue};
pub use tx::{Offload, QueueState, Segment, Tso, TxError, TxFlags, TxHandle, TxQueue};
