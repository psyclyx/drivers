//! # pure-igb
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
//! | [`wire`] | advanced Tx data/context and Rx descriptors, encode/decode, usable alone |
//! | [`tx`] / [`rx`] | the data path: `hw::DescRing`s of 16-byte descriptors, sync, `#[inline]` |
//! | [`irq`] | cause decoding, IVAR/MSIXBM placement, `EIMS` masks, ITR moderation as pure functions |
//! | [`rss`] | RSS key, redirection table and `MRQC` encoders |
//! | [`mac`] | receive address/multicast/VLAN filters, flow control, PCIe master disable, LEDs, counters |
//! | [`phy`] | `MDIC` access (IGP paging, direct 82580+), identification, reset, autoneg, per-PHY link setup |
//! | [`nvm`] | `EERD` reads, I210 shadow RAM and iNVM, checksums per MAC, MAC address, configuration words |
//! | [`sem`] | `SWSM`, `SW_FW_SYNC` and `EECD` grant as pure protocols |
//! | [`hw`] | the borrowed register/clock context and [`Timeouts`] |
//! | [`ctrl`] | the async control path: [`Controller`], [`Config`] |
//! | [`quirks`] | `igb_pci_tbl`, `enum e1000_mac_type` and `IGB_FLAG_*` as data |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements three traits from `pure-hw`: [`Mmio`](hw::Mmio)
//! over BAR0, [`DmaBuffer`](hw::DmaBuffer) over memory the device can
//! reach, and [`Hal`](hw::Hal) for the clock, sleeping, barriers and
//! logging. Every mutable piece of driver state is a value the caller owns
//! and protects however it likes:
//!
//! * one [`Controller<H>`](ctrl::Controller): the register handle and the
//!   [`Mac`](mac::Mac), [`Phy`](phy::Phy), [`Nvm`](nvm::Nvm) and
//!   [`Semaphore`](sem::Semaphore) components, plus link, interrupt-mask
//!   and lifecycle state. Driven by one task (its `async fn`s hold
//!   `&mut self`).
//! * one [`TxQueue<H>`](tx::TxQueue) per hardware transmit queue (up to 16):
//!   the descriptor memory and a register handle it uses only for its
//!   `TDT`. The unit of exclusive access for transmit.
//! * one [`RxQueue<H>`](rx::RxQueue) per receive queue: the descriptor
//!   memory and its `RDT`. The unit of exclusive access for receive.
//! * all frame buffers: the caller maps them and hands in `BusAddr`s
//!   ([`hw::Segment`], [`RxQueue::refill`](rx::RxQueue::refill)); it
//!   keeps each transmit's [`TxHandle`] until
//!   [`reclaim`](tx::TxQueue::reclaim) says the hardware is done. The
//!   driver never reads or writes payload.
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
//! | recover | `IrqEvents::reset_required` (`DRSTA`), a Tx hang, [`Error::ControllerGone`] → down, reset, configure, up | `igb_reset_task()` |
//!
//! ## Wiring it into a kernel
//!
//! What Linux `igb_probe()` + `igb_open()` do, as the caller's sequence:
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci_config(&pci_config)?                 // quirks::board_for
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
//!   ctrl.set_vlan_filter(hal, 0, true)                          // what the 8021q core adds
//!
//! interrupt (legacy/MSI, or the MSI-X "other" vector):
//!   ev = ctrl.handle_icr(hal)                                   // reads ICR; LSC -> get_link_status
//!   if ev.link_change { run the watchdog }   if ev.reset_required { schedule recovery }
//!   poll rx and tx; ctrl.rearm_queue(hal, eims) / ctrl.rearm_other(hal)
//!
//! watchdog (every 2 s and after LSC):
//!   match ctrl.watchdog(hal).await? { LinkEvent::Up{..} => carrier on, Down => carrier off, NoChange => {} }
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
//! close: ctrl.down(hal).await; ctrl.reset(hal).await; tx.reset(); rx.reset(); ctrl.release_hw_control(hal)
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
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
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, LinkEvent, LinkState, RxMode, State};
pub use ctx::Timeouts;
pub use error::{Error, Invalid, Wait};
pub use hw::PciId;
pub use irq::{IntMode, IrqEvents};
pub use mac::{Duplex, FcMode, Speed};
pub use quirks::{BoardInfo, MacType, MediaType, Quirks};
pub use rx::{Rx, RxDrop, RxFrame, RxOptions, RxQueue};
pub use tx::{Offload, Segment, Tso, TxError, TxFlags, TxHandle, TxLimits, TxQueue};
