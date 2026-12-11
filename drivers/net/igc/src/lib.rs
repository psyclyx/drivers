//! # pure-igc
//!
//! A pure, verified, `no_std` driver for Intel's I225/I226 2.5 GbE
//! controllers (and the I220-V/I221-V parts that share them): the hardware
//! knowledge of Linux `drivers/net/ethernet/intel/igc/` without the kernel.
//! Register layouts, the reset and initialisation order, the internal
//! GPY PHY with its MMD window and 2.5G advertisement, the flash-backed
//! NVM, the `SWSM`/`SW_FW_SYNC` semaphores and their "clear once" quirk,
//! flow control, EEE and LTR, the MSI-X layout, interrupt moderation, RSS,
//! the I225 link debounce, the I226 ASPM L1.2 and I225-V PTM errata, and
//! every timeout come from Linux and are cited where used; nothing of
//! Linux's structure (napi, `netdev_ops`, `sk_buff`, `dma_map_*`,
//! workqueues, `struct igc_adapter`) is.
//!
//! The I225 is an igb descendant and this crate reads like `pure-igb`:
//! the same layers, the same ownership, the same descriptor codecs with
//! the I225's changes (see [`wire`]).
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | register map: `Reg` consts and `bitfield!` types, Linux names |
//! | [`wire`] | advanced Tx data/context and Rx descriptors, the inline Rx timestamp, usable alone |
//! | [`tx`] / [`rx`] | the data path: `hw::DescRing`s, sync, `#[inline]` |
//! | [`irq`] | cause decoding, `IVAR` placement, `EIMS`, ITR moderation as pure functions |
//! | [`rss`] | RSS key, redirection table and `MRQC` encoders |
//! | [`mac`] | address and multicast filters, flow control, speed/duplex, master disable, counters |
//! | [`phy`] | `MDIC` and MMD access, identification, reset, 2.5G autoneg, forced speed, power |
//! | [`nvm`] | the flash interface: shadow-RAM read/write, checksum, flash update |
//! | [`sem`] | `SWSM` and `SW_FW_SYNC` as pure protocols |
//! | [`eee`] | EEE and the LTR thresholds |
//! | [`stats`] | the clear-on-read counters accumulated |
//! | [`hw`] | the borrowed register/clock context and [`Timeouts`] |
//! | [`ctrl`] | the async control path: [`Controller`], [`Config`] |
//! | [`quirks`] | `igc_pci_tbl`, the per-id errata, `IGC_FLAG_*` |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0,
//! [`DmaBuffer`](hw::DmaBuffer) over device-visible memory and
//! [`Hal`](hw::Hal) for the clock, sleeping, barriers and logging.
//! Every mutable piece of driver state is a value the caller owns:
//!
//! * one [`Controller<H>`](ctrl::Controller): the register handle, the
//!   [`Mac`](mac::Mac), [`Phy`](phy::Phy), [`Nvm`](nvm::Nvm) and
//!   [`Semaphore`](sem::Semaphore) components, link, interrupt, EEE and
//!   statistics state. Driven by one task (its `async fn`s take
//!   `&mut self`).
//! * one [`TxQueue<H>`](tx::TxQueue) per transmit queue (up to 4): the
//!   descriptor memory and a register handle used only for its `TDT`.
//! * one [`RxQueue<H>`](rx::RxQueue) per receive queue: the descriptor
//!   memory and its `RDT`.
//! * all frame buffers: the caller maps them and hands in `BusAddr`s
//!   ([`hw::Segment`], [`RxQueue::refill`](rx::RxQueue::refill)) and
//!   keeps each [`TxHandle`] until [`reclaim`](tx::TxQueue::reclaim). The
//!   driver never reads or writes payload.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes
//! `&mut self`. The caller may drive the `Controller` from one task, use
//! each queue from one context, and use queues concurrently with each
//! other and with the watchdog: they share no state and touch disjoint
//! registers (their own `TDT`/`RDT`). The exceptions are
//! [`Controller::configure`](ctrl::Controller::configure),
//! [`configure_tx_ring`](ctrl::Controller::configure_tx_ring) and
//! [`configure_rx_ring`](ctrl::Controller::configure_rx_ring), which take
//! the queue `&mut`.
//!
//! Memory ordering is the driver's: every `TDT`/`RDT` store follows a
//! [`Fence::DmaWrite`](hw::Fence), every descriptor read after a
//! completion is seen follows a `Fence::DmaRead`, with
//! `DmaBuffer::sync_for_*` around the accesses.
//!
//! ## Waiting
//!
//! Data-path methods never wait, format or take a `Duration`. Control-path
//! methods are `async fn` and yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep); every wait is bounded by a
//! [`Timeouts`] value ([`Timeouts::LINUX`]) carried in
//! [`Config::timeouts`](ctrl::Config::timeouts).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `STATUS`, `EECD`; writes nothing) | `igc_probe()` up to `get_invariants` |
//! | handoff | [`get_hw_control`](ctrl::Controller::get_hw_control) / [`release_hw_control`](ctrl::Controller::release_hw_control) (`CTRL_EXT.DRV_LOAD`) | `igc_get_hw_control()` / `igc_release_hw_control()` |
//! | reset | [`init_pci`](ctrl::Controller::init_pci), [`probe`](ctrl::Controller::probe) once, then [`reset`](ctrl::Controller::reset) | `igc_probe()`'s hardware half, `igc_reset()` |
//! | configure | [`configure`](ctrl::Controller::configure) (filters, `TCTL`, RSS, `RCTL`, rings, FIFO flush) | `igc_configure()` |
//! | start | [`up`](ctrl::Controller::up) | `igc_up()` |
//! | stop | [`down`](ctrl::Controller::down) | `igc_down()` |
//! | recover | `IrqEvents::reset_required` (`DRSTA`), a Tx hang, Tx work stuck without link, [`Error::ControllerGone`] → down, reset, configure, up | `igc_reset_task()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci_config(&pci_config)?                // quirks::board_for
//!   ctrl = Controller::new(bar0, cfg)?                         // reads STATUS/EECD only
//!   ctrl.init_pci(&pci_config)                                 // I226: ASPM L1.2 off
//!   mac  = ctrl.probe(hal, platform_mac).await?                // PHY, reset, NVM, MAC, igc_reset
//!
//! open:
//!   tx = TxQueue::new(tx_mem, ctrl.mmio_handle(), 0, 256)?
//!   rx = RxQueue::new(rx_mem, ctrl.mmio_handle(), 0, 256, ctrl.rx_options())?
//!   ctrl.power_up_link(hal).await?                             // igc_power_up_link()
//!   ctrl.configure(hal, &mut tx, &mut rx, RxMode { .. }).await?
//!   rx.refill(buffers); rx.ring_doorbell(hal)
//!   ctrl.up(hal)
//!
//! interrupt:
//!   ev = ctrl.handle_icr(hal)          // LSC -> run the watchdog now; DRSTA -> recover
//!   poll rx/tx; ctrl.update_itr(hal, vector, rx_work, tx_work); ctrl.rearm_queue(hal, eims) / rearm_other
//!
//! watchdog (every ctrl.next_watchdog(), and after LSC):
//!   match ctrl.watchdog(hal).await? { LinkEvent::Up{..} => carrier on,
//!                                     LinkEvent::Down => { carrier off; if tx.has_pending_work() { recover } }, _ => {} }
//!
//! transmit:  h = tx.transmit(hal, segments, TxFlags { .. })?; later tx.reclaim(hal, &h)
//! receive:   while let Some(r) = rx.receive(hal) { deliver; rx.post(buf) } rx.ring_doorbell(hal)
//! close:     ctrl.down(hal).await; ctrl.reset(hal).await; ctrl.disable_tx_ring_hw(hal, 0); tx.reset(); rx.reset()
//! remove:    ctrl.release_hw_control(hal)
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "igc";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod ctx;
pub mod eee;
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
pub mod stats;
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
pub use quirks::{BoardInfo, Family, Quirks};
pub use rx::{Rx, RxDrop, RxFrame, RxOptions, RxQueue};
pub use tx::{Offload, Segment, Tso, TstampRequest, TxError, TxFlags, TxHandle, TxQueue};
