//! # halos-igc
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
//! The I225 is an igb descendant and this crate reads like `halos-igb`:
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
//! | (shared) | `MDIC`, `EERD`/`EEWR`, the `SWSM`/`SW_FW_SYNC` semaphores, advanced descriptors, ITR, RSS, filters and counters are `intel_eth`'s; MAC addresses, pause resolution, MII/MMD names and the Toeplitz key are `eth`'s |
//! | [`eee`] | EEE and the LTR thresholds |
//! | [`stats`] | the clear-on-read counters accumulated |
//! | [`ctx`] | the borrowed register/clock context components take |
//! | [`ctrl`] | the async control path: [`Controller`], [`Config`], [`Timeouts`], [`IrqHandle`] |
//! | [`quirks`] | `igc_pci_tbl`, the per-id errata, `IGC_FLAG_*` |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0,
//! [`DmaBuffer`](hw::DmaBuffer) over device-visible memory,
//! [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the control path's
//! clock, sleeping and diagnostics, and [`Barrier`](hw::Barrier) for the
//! data path's fences. Each value is generic over only what it touches.
//! Every mutable piece of driver state is a value the caller owns:
//!
//! * one [`Controller<M>`](ctrl::Controller): the register handle, the
//!   [`Mac`](mac::Mac), [`Phy`](phy::Phy), [`Nvm`](nvm::Nvm) and
//!   [`Semaphore`](ctx::Semaphore) components, link, interrupt, EEE and
//!   statistics state. Driven by one task (its `async fn`s take
//!   `&mut self`).
//! * one [`TxQueue<M, D>`](tx::TxQueue) per transmit queue (up to 4): the
//!   descriptor memory and a register handle used only for its `TDT`.
//! * one [`RxQueue<M, D>`](rx::RxQueue) per receive queue: the descriptor
//!   memory and its `RDT`.
//! * one [`IrqHandle<M>`](ctrl::IrqHandle) per interrupt context: a
//!   register handle that reads and acknowledges `ICR` and re-arms
//!   vectors, with no `hal` and no driver state, so it runs while a
//!   control-path `async fn` holds the controller.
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
//! Memory ordering is the driver's: every `TDT`/`RDT` store, and the queue
//! enable after `configure_*_ring` zeroes a ring, follows a
//! [`Fence::DmaWrite`](hw::Fence), every descriptor read after a
//! completion is seen follows a `Fence::DmaRead`, with
//! `DmaBuffer::sync_for_*` around the accesses.
//!
//! ## Waiting
//!
//! Data-path methods never wait, format or take a `Duration`. Control-path
//! methods are `async fn` and yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep); every wait is a labelled
//! `hw::wait` bounded by a
//! [`Timeouts`] value ([`Timeouts::LINUX`]) carried in
//! [`Config::timeouts`](ctrl::Config::timeouts).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `STATUS`, `EECD`; writes nothing) | `igc_probe()` up to `get_invariants` |
//! | handoff | [`get_hw_control`](ctrl::Controller::get_hw_control) / [`release_hw_control`](ctrl::Controller::release_hw_control) (`CTRL_EXT.DRV_LOAD`) | `igc_get_hw_control()` / `igc_release_hw_control()` |
//! | reset | [`init_pci`](ctrl::Controller::init_pci), [`identify`](ctrl::Controller::identify) once, then [`reset`](ctrl::Controller::reset) | `igc_probe()`'s hardware half, `igc_reset()` |
//! | configure | [`configure`](ctrl::Controller::configure) (filters, `TCTL`, RSS, `RCTL`, rings, FIFO flush) | `igc_configure()` |
//! | start | [`up`](ctrl::Controller::up) | `igc_up()` |
//! | stop | [`down`](ctrl::Controller::down) | `igc_down()` |
//! | recover | `Irq::reset_required` (`DRSTA`), a Tx hang, Tx work stuck without link, `Error::Gone` → down, reset, configure, up | `igc_reset_task()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! attach:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?   // quirks::board_for
//!   ctrl = Controller::new(bar0, cfg)?                         // reads STATUS/EECD only
//!   ctrl.init_pci(&pci_config)                                 // I226: ASPM L1.2 off
//!   irq  = ctrl.irq_handle()                                    // to the interrupt context
//!   mac  = ctrl.identify(hal, platform_mac).await?             // PHY, reset, NVM, MAC, igc_reset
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
//!   i = irq.take_irq()                 // reads and acks ICR; no hal, no state
//!   ctrl.on_irq(i)                     // (owner) LSC -> run the watchdog now; i.reset_required -> recover
//!   poll rx/tx; ctrl.update_itr(vector, rx_work, tx_work); irq.rearm_queue(eims) / irq.rearm_other()
//!
//! watchdog (at the returned deadline, and after LSC):
//!   w = ctrl.watchdog(hal).await?;  schedule the next run at w.next
//!   match w.event { LinkEvent::Up{..} => carrier on,
//!                   LinkEvent::Down => { carrier off; if tx.has_pending_work() { recover } }, _ => {} }
//!
//! transmit:  h = tx.transmit(hal, segments, TxFlags { .. })?; later tx.reclaim(hal, &h)
//! receive:   while let Some(r) = rx.receive(hal) { deliver; rx.post(buf) } rx.ring_doorbell(hal)
//! close:     ctrl.down(hal).await; ctrl.reset(hal).await; ctrl.disable_tx_ring_hw(0); tx.reset(); rx.reset()
//! remove:    ctrl.release_hw_control(); tx.into_buffer(); rx.into_buffer()      // the descriptor memory back
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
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
pub mod stats;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Config, Controller, IrqHandle, LinkEvent, LinkState, RxMode, State, Timeouts, Watchdog,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use hw::{PciId, PciKey};
pub use irq::{IntMode, Irq};
pub use mac::{Duplex, FcMode, Speed};
pub use quirks::{BoardInfo, Family, Quirks};
pub use rx::{Rx, RxDrop, RxFrame, RxOptions, RxQueue};
pub use tx::{Offload, Segment, Tso, TstampRequest, TxError, TxFlags, TxHandle, TxQueue};
