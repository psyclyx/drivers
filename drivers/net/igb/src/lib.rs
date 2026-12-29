//! # halos-igb
//!
//! A pure, verified, `no_std` driver for Intel's igb gigabit Ethernet
//! family (82575/82576/82580/I350/I354/I210/I211): the hardware knowledge
//! of Linux `drivers/net/ethernet/intel/igb/` without the kernel. Register
//! layouts, reset and initialisation ordering, the PHY and NVM access
//! protocols with their hardware semaphores, flow-control resolution, the
//! three MSI-X vector schemes, interrupt moderation, RSS and every timeout
//! come from Linux (and the 82576EB datasheet) and are cited where used;
//! nothing of Linux's structure (napi, `netdev_ops`, `sk_buff`,
//! `dma_map_*`, workqueues, `struct igb_adapter`) is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | register map: `Reg` consts and `bitfield!` types, Linux names |
//! | [`wire`] | `intel_eth::desc`: the advanced Tx data/context and Rx descriptors igb shares with igc, usable alone |
//! | [`tx`] / [`rx`] | the data path: `hw::DescRing`s of 16-byte descriptors, sync, `#[inline]` |
//! | [`irq`] | [`IrqHandle`], cause decoding, IVAR/MSIXBM placement, `EIMS` masks; ITR moderation from `intel_eth::itr` |
//! | [`rss`] | RSS key, redirection table and `MRQC` encoders |
//! | [`mac`] | receive address/multicast/VLAN filters, flow control, PCIe master disable, LEDs, counters |
//! | [`phy`] | `MDIC` access (IGP paging, direct 82580+), identification, reset, autoneg, per-PHY link setup |
//! | [`nvm`] | `EERD` reads, I210 shadow RAM and iNVM, checksums per MAC, MAC address, configuration words |
//! | [`sem`] | igb's use of `intel_eth::sem` (`SMBI` policy per MAC, the 82575 NVM grant) |
//! | [`stats`] | `igb_update_stats()`'s read tables over `intel_eth::stats::HwStats` |
//! | [`ctx`] | the borrowed register/clock context a register sequence runs in |
//! | [`ctrl`] | the async control path: [`Controller`], [`Config`], [`Timeouts`] |
//! | [`quirks`] | `igb_pci_tbl`, `enum e1000_mac_type` and `IGB_FLAG_*` as data |
//! | [`error`] | the `hw::errors!` vocabulary (shared rows take `intel_eth`'s values) |
//!
//! ## Who owns what
//!
//! The caller implements three traits from `halos-hw`: [`Mmio`](hw::Mmio)
//! over BAR0, [`DmaBuffer`](hw::DmaBuffer) over memory the device can
//! reach, and the clock, sleep, barrier and diagnostics traits of
//! `halos-hw`: the data path asks only for [`Barrier`](hw::Barrier), a wait
//! for [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag), the interrupt path for
//! nothing. Every mutable piece of driver state is a value the caller owns
//! and protects however it likes:
//!
//! * one [`Controller<M>`](ctrl::Controller): the register handle and the
//!   [`Mac`](mac::Mac), [`Phy`](phy::Phy), [`Nvm`](nvm::Nvm) and
//!   [`Semaphore`](sem::Semaphore) components, plus link, interrupt-mask
//!   and lifecycle state. Driven by one task (its `async fn`s hold
//!   `&mut self`).
//! * one [`TxQueue<M, D>`](tx::TxQueue) per hardware transmit queue (up to 16):
//!   the descriptor memory and a register handle it uses only for its
//!   `TDT`. The unit of exclusive access for transmit.
//! * one [`RxQueue<M, D>`](rx::RxQueue) per receive queue: the descriptor
//!   memory and its `RDT`. The unit of exclusive access for receive.
//! * all frame buffers: the caller maps them and hands in `BusAddr`s
//!   ([`hw::Segment`], [`RxQueue::refill`](rx::RxQueue::refill)); it
//!   keeps each transmit's [`TxHandle`] until
//!   [`reclaim`](tx::TxQueue::reclaim) says the hardware is done. The
//!   driver never reads or writes payload.
//! * any number of [`IrqHandle<M>`](irq::IrqHandle)s (`Controller::irq_handle`, `M:
//!   Clone`): a register handle and the masks fixed at attach.
//!   `take_irq` reads and acknowledges `ICR` with no `hal` and none of
//!   the controller's state, so an interrupt is taken even while a
//!   control operation holds the controller; its owner applies the result
//!   with [`Controller::on_irq`](ctrl::Controller::on_irq).
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. The caller may:
//!
//! * drive the `Controller` from one task at a time;
//! * use each `TxQueue` and `RxQueue` from one context at a time;
//! * use queues concurrently with each other and with the controller's
//!   watchdog: they share no state and touch disjoint registers (their own
//!   `TDT`/`RDT` versus everything else). The exceptions are
//!   [`Controller::configure`](ctrl::Controller::configure),
//!   [`configure_tx_ring`](ctrl::Controller::configure_tx_ring) and
//!   [`configure_rx_ring`](ctrl::Controller::configure_rx_ring), which take
//!   the queue `&mut` and so cannot race it.
//!
//! Memory ordering is the driver's: every `TDT`/`RDT` store is preceded by
//! the [`Fence::DmaWrite`](hw::Fence) of Linux's `dma_wmb()`, every
//! descriptor read after `DD` by the `Fence::DmaRead` of its `dma_rmb()`,
//! with `DmaBuffer::sync_for_*` around the accesses. The caller only
//! implements the fences.
//!
//! ## Waiting
//!
//! Data-path methods ([`TxQueue::transmit`](tx::TxQueue::transmit),
//! [`reclaim`](tx::TxQueue::reclaim), [`RxQueue::receive`](rx::RxQueue::receive),
//! [`refill`](rx::RxQueue::refill)) never wait, format or take a
//! `Duration`. Control-path methods are `async fn` and yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep); every wait is bounded by a
//! [`Timeouts`] value taken from Linux ([`Timeouts::LINUX`]), carried in
//! [`Config::timeouts`](ctrl::Config::timeouts).
//!
//! ## Lifecycle
//!
//! The stages every driver in this workspace shares, in igb's words:
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `STATUS`, `CTRL_EXT`, `FWSM`, `EECD`; writes nothing) | `igb_probe()` up to `get_invariants` |
//! | handoff | [`get_hw_control`](ctrl::Controller::get_hw_control) / [`release_hw_control`](ctrl::Controller::release_hw_control) (`CTRL_EXT.DRV_LOAD`) | `igb_get_hw_control()` / `igb_release_hw_control()` |
//! | reset | [`init_pci`](ctrl::Controller::init_pci) once, then [`reset`](ctrl::Controller::reset) | `igb_reset()` (`reset_hw` + `init_hw`) |
//! | configure | [`configure`](ctrl::Controller::configure) (filters, `TCTL`, RSS, `RCTL`, rings) | `igb_configure()` |
//! | start | [`up`](ctrl::Controller::up) | `igb_up()` |
//! | stop | [`down`](ctrl::Controller::down) | `igb_down()` |
//! | recover | `IrqEvents::reset_required` (`DRSTA`), a Tx hang, `Error::Gone` → down, reset, configure, up | `igb_reset_task()` |
//!
//! ## Wiring it into a kernel
//!
//! What Linux `igb_probe()` + `igb_open()` do, as the caller's sequence:
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?     // quirks::board_for; None: not ours
//!   ctrl = Controller::new(bar0, cfg)?                          // reads STATUS/CTRL_EXT/FWSM/EECD only
//!   ctrl.init_pci(&pci_config)                                  // PCIe completion timeout
//!   ctrl.reset(hal).await?                                      // PHY id, igb_reset
//!   ctrl.validate_nvm_checksum(hal).await?
//!   mac  = ctrl.read_mac_addr(hal).await?
//!
//! open:
//!   tx = TxQueue::new(tx_ring_mem, ctrl.mmio_handle(), 0, 256)?
//!   rx = RxQueue::new(rx_ring_mem, ctrl.mmio_handle(), 0, 256, ctrl.rx_options())?
//!   ctrl.configure(hal, &mut tx, &mut rx, RxMode { .. }).await? // DRV_LOAD, filters, TCTL, MRQC, RCTL, rings
//!   rx.refill(buffers.map(|b| b.bus_addr)); rx.ring_doorbell(hal)  // post every buffer
//!   ctrl.up(hal)                                                // GPIE/IVAR, EITR, IMS/EIMS
//!   irq  = ctrl.irq_handle()                                    // for the interrupt context
//!   ctrl.set_vlan_filter(hal, 0, true)                          // what the 8021q core adds
//!
//! interrupt (legacy/MSI, or the MSI-X "other" vector):
//!   ev = irq.take_irq()                                         // reads ICR; no hal, no controller
//!   (owner) if ctrl.on_irq(ev) { run the watchdog now }   if ev.reset_required { schedule recovery }
//!   poll rx and tx; irq.rearm_queue(eims) / irq.rearm_other()
//!
//! watchdog (at the deadline it returns, and at once after an LSC):
//!   (ev, next) = ctrl.watchdog(hal).await?                     // never sleeps; next is 2 s away,
//!   match ev { LinkEvent::Up{..} => carrier on, Down => off, NoChange => {} }  // or 100 ms while the partner's receiver settles
//!
//! transmit (owner of tx):
//!   h = tx.transmit(hal, segments.iter().copied(), TxFlags { offload, vlan, .. })?
//!   keep h with the frame; later: if tx.reclaim(hal, &h) { free the frame }
//!
//! receive (owner of rx):
//!   while let Some(r) = rx.receive(hal) { match r { Rx::Frame(f) => deliver buffer[f.slot], f.len (until f.eop);
//!                                                   Rx::Dropped{..} => discard pieces }
//!                                         rx.post(new_buffer); }
//!   rx.ring_doorbell(hal)
//!
//! close: ctrl.down(hal).await; ctrl.reset(hal).await; tx.reset(); rx.reset(); ctrl.release_hw_control()
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "igb";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod ctx;
pub mod error;
pub mod irq;
pub mod mac;
pub mod nvm;
pub mod phy;
pub mod quirks;
pub mod regs;
pub mod rss;
pub mod rx;
pub mod sem;
pub mod sfp;
pub mod stats;
pub mod tx;
pub use intel_eth::desc as wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, LinkEvent, LinkState, RxMode, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use hw::{PciId, PciKey};
pub use irq::{IntMode, IrqEvents, IrqHandle};
pub use mac::{Duplex, FcMode, Speed};
pub use quirks::{BoardInfo, MacType, MediaType, Quirks};
pub use rx::{Rx, RxDrop, RxFrame, RxOptions, RxQueue};
pub use tx::{Offload, Segment, Tso, TxError, TxFlags, TxHandle, TxLimits, TxQueue};
