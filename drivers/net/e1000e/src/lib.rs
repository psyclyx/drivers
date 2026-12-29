//! # halos-e1000e
//!
//! A pure, verified, `no_std` driver for Intel's e1000e gigabit Ethernet
//! family (82571/82572/82573/82574/82583 and ICH8-ICH10/PCH): the hardware
//! knowledge of Linux `drivers/net/ethernet/intel/e1000e/` without the
//! kernel. Register layouts, reset and initialisation ordering, PHY and NVM
//! access protocols, flow control resolution, the K1/ULP/LPLU workarounds,
//! interrupt moderation and every timeout come from Linux (and the Intel
//! datasheets) and are cited where used; nothing of Linux's structure
//! (napi, `netdev_ops`, `sk_buff`, `dma_map_*`, workqueues,
//! `struct e1000_adapter`) is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | register map: `Reg` consts and `bitfield!` types, Linux names |
//! | [`wire`] | Tx/Rx descriptor encode/decode, usable alone |
//! | [`tx`] / [`rx`] | the data path: `hw::DescRing`s of 16-byte descriptors, sync, `#[inline]` |
//! | [`irq`] | interrupt cause decoding, the [`IrqHandle`] interrupt context, MSI-X vectors, ITR moderation |
//! | [`mac`] | the MAC: filters, flow control, link detection, generic link setup |
//! | [`phy`] | the PHY: MDIC access, paging schemes, wakeup page, autoneg, cable/polarity |
//! | [`nvm`] | the NVM: `EERD` reads, checksum, MAC address, configuration words |
//! | [`sem`] | hardware semaphores (`SWSM`, `EXTCNF_CTRL`, `EECD`) as pure protocols |
//! | [`stats`] | the per-family statistics read plan over `intel_eth::stats` |
//! | [`chip`] | one row per MAC type: every behaviour Linux selects with a `switch (mac.type)`, as data |
//! | [`lan`] | the 82571/82572/82573/82574/82583 reset, init and link sequences |
//! | [`pch`] | ICH/PCH by concern: [`flash`](pch::flash), [`phy`](pch::phy), [`power`](pch::power) (EEE, K1, ULP), [`link`](pch::link), [`filters`](pch::filters) |
//! | [`ctx`] | the borrowed environment component methods run in |
//! | [`ctrl`] | the async control path: `Controller`, `Config`, `Timeouts`, `Retries`, `Detected` |
//! | [`quirks`] | `e1000_pci_tbl`, `e1000_info` and the configuration `FLAG_*`/`FLAG2_*` bits as data |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements the `hw` effect traits it is asked for, and no
//! more: [`Mmio`](hw::Mmio) over BAR0 (and the flash BAR on pre-SPT ICH
//! parts), [`DmaBuffer`](hw::DmaBuffer) over memory the device can reach,
//! [`Barrier`](hw::Barrier) for the data path, and [`Sleep`](hw::Sleep) +
//! [`Diag`](hw::Diag) for the control path. Three contexts, three values: Every mutable piece of driver state is a
//! value the caller owns and protects however it likes:
//!
//! * one [`Controller<M>`](ctrl::Controller): the register handle and the
//!   [`Mac`](mac::Mac), [`Phy`](phy::Phy), [`Nvm`](nvm::Nvm) and
//!   [`Semaphore`](sem::Semaphore) components it composes, plus the link,
//!   ITR and lifecycle state. Driven by one task (its `async fn`s hold
//!   `&mut self`).
//! * one [`TxQueue<M, D>`](tx::TxQueue) per hardware transmit queue: owns the
//!   descriptor memory and a register handle for `TDT`. The unit of
//!   exclusive access for transmit.
//! * one [`RxQueue<M, D>`](rx::RxQueue) per receive queue: owns the descriptor
//!   memory and a handle for `RDT`. The unit of exclusive access for receive.
//! * one [`IrqHandle<M>`](irq::IrqHandle) per interrupt handler
//!   ([`Controller::irq_handle`](ctrl::Controller::irq_handle)): a register
//!   handle and the masks fixed at attach. Its
//!   [`take_irq`](irq::IrqHandle::take_irq) reads and acknowledges `ICR` with
//!   no `hal` (it cannot wait or log) and never needs the controller, so a
//!   long control operation (a reset, a watchdog run) cannot hold the
//!   interrupt off; the owner applies the result with
//!   [`Controller::on_irq`](ctrl::Controller::on_irq).
//! * all frame buffers: the caller maps them and hands in `BusAddr`s
//!   ([`hw::Segment`], [`RxQueue::refill`](rx::RxQueue::refill)); it keeps
//!   the [`tx::TxHandle`] of each transmit until
//!   [`reclaim`](tx::TxQueue::reclaim) says the hardware is done. The driver
//!   never reads or writes payload.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. The caller may:
//!
//! * drive the `Controller` from one task at a time;
//! * use the `TxQueue` from one context at a time (the transmitting CPU
//!   plus the reclaiming handler, with the caller's own exclusion), and the
//!   `RxQueue` likewise;
//! * use `TxQueue` and `RxQueue` concurrently with each other and with the
//!   controller's watchdog: they share no state and touch disjoint
//!   registers (`TDT`, `RDT` versus everything else). The one exception is
//!   [`Controller::configure_tx`](ctrl::Controller::configure_tx)/
//!   [`configure_rx`](ctrl::Controller::configure_rx), which take the queue
//!   `&mut` and so cannot race it.
//!
//! Memory ordering is the driver's: every `TDT`/`RDT` store is preceded by
//! the [`Fence::DmaWrite`](hw::Fence) Linux's `wmb()` implies, every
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
//! [`ctrl::Timeouts`] value taken from Linux ([`Timeouts::LINUX`](ctrl::Timeouts::LINUX)),
//! carried in [`Config::timeouts`](ctrl::Config::timeouts).
//!
//! ## Lifecycle
//!
//! The stages every driver in this workspace shares, in e1000e's words:
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `STATUS`, `EECD`, `CTRL_EXT`, `FWSM`; writes nothing) | `e1000_probe()` up to `get_variants` |
//! | handoff | [`get_hw_control`](ctrl::Controller::get_hw_control) / [`release_hw_control`](ctrl::Controller::release_hw_control) (tell firmware who drives the MAC) | `e1000e_get_hw_control()` / `e1000e_release_hw_control()` |
//! | reset | [`reset`](ctrl::Controller::reset) | `e1000e_reset()` (`reset_hw` + `init_hw`) |
//! | configure | [`configure`](ctrl::Controller::configure) (filters, `TDBA..`, `RCTL`, `RDBA..`) | `e1000_configure()` |
//! | start | [`up`](ctrl::Controller::up) | `e1000e_up()` |
//! | stop | [`down`](ctrl::Controller::down) | `e1000e_down()` |
//! | recover | [`LinkEvent::ResetRequired`], `Fault::PhyHung`, `Fault::DoorbellRejected` → down, reset, configure, up | `e1000_reset_task()` |
//!
//! [`ctrl::State`] implements `hw::lifecycle::Staged` (`New` → Attached,
//! `Reset` → Reset, `Up` → Running, `Down` → Stopped, `Failed` → Failed);
//! every transition goes through `hw::lifecycle::enter`, so an observing
//! caller sees each one as an `hw::Event::Entered`.
//!
//! ## Wiring it into a kernel
//!
//! What Linux `e1000_probe()` + `e1000e_open()` do, as the caller's sequence:
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?      // None: e1000_pci_tbl does not bind it
//!   ctrl = Controller::new(bar0, flash_bar, cfg)?               // reads STATUS/EECD/CTRL_EXT/FWSM only
//!   ctrl.reset(hal).await?                                      // e1000e_reset: PHY id, reset_hw, init_hw, link
//!   ctrl.validate_nvm_checksum(hal).await?
//!   mac  = ctrl.read_mac_addr(hal).await?
//!
//! open:
//!   tx = TxQueue::new(tx_ring_mem, ctrl.mmio_handle(), 0, 256)?
//!   rx = RxQueue::new(rx_ring_mem, ctrl.mmio_handle(), 0, 256, ctrl.rx_options())?
//!   ctrl.configure(hal, &mut tx, &mut rx, RxMode { .. }).await?  // filters, TDBA.., RCTL, RDBA..
//!   rx.refill(buffers.map(|b| b.bus_addr)); rx.ring_doorbell(hal)?       // post every buffer
//!   ctrl.up(hal)                                                // MSI-X IVAR, IMS, trigger LSC
//!   irq = ctrl.irq_handle()                                      // for the interrupt handler
//!
//! interrupt handler (legacy/MSI), or MSI-X "other" vector (no hal, no controller):
//!   i = irq.take_irq()                                           // reads and acks ICR
//!   hand i to the owner: ctrl.on_irq(&i)                         // LSC -> get_link_status
//!   if i.events.link_change { run the watchdog now }
//!   if i.events.rx { poll rx } if i.events.tx { reclaim tx }
//!
//! watchdog (when it asks, and after LSC; it returns its next deadline instead of sleeping):
//!   (ev, next) = ctrl.watchdog(hal, now).await?; schedule it again at `next`
//!   match ev { LinkEvent::Up{..} => carrier on, Down => carrier off,
//!                                      ResetRequired => down + reset + configure + up, NoChange => {} }
//!   ctrl.poke_rx()                                            // ICS so the ring is cleaned
//!
//! transmit (owner of tx):
//!   h = tx.transmit(hal, segments.iter().copied(), TxFlags { offload, vlan, .. })?
//!   keep h with the frame; on TxDW/poll: if let Some(st) = tx.reclaim(hal, &h) { free the frame }
//!
//! receive (owner of rx):
//!   while let Some(r) = rx.receive(hal) { match r { Rx::Frame(f) => deliver buffer[f.slot], f.len;
//!                                                   Rx::Dropped{slot,..} => {} }
//!                                         rx.post(new_buffer); }
//!   rx.ring_doorbell(hal)?
//!
//! close: ctrl.down(hal).await; tx.reset(); rx.reset(); ctrl.release_hw_control(hal)
//! recovery: on Error::DoorbellRejected, Error::Device(Fault::PhyHung), LinkEvent::ResetRequired or a Tx hang
//!   (tx_timeout_factor * your timer): down, reset, configure, refill, up.
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "e1000e";

#[cfg(test)]
extern crate std;

pub mod chip;
pub mod ctrl;
pub mod ctx;
pub mod error;
pub mod irq;
pub mod lan;
pub mod mac;
pub mod nvm;
pub mod pch;
pub mod phy;
pub mod quirks;
pub mod regs;
pub mod rx;
pub mod sem;
pub mod stats;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use chip::Chip;
pub use ctrl::{
    Config, Controller, Detected, LinkEvent, LinkState, Retries, RxMode, State, Timeouts,
};
pub use ctx::Hw;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use hw::PciId;
pub use irq::{IntMode, Irq, IrqEvents, IrqHandle};
pub use mac::{Duplex, FcMode, Speed};
pub use quirks::{Board, BoardInfo, MacType, MediaType, PhyType, Quirks};
pub use rx::{Rx, RxDrop, RxFormat, RxFrame, RxOptions, RxQueue};
pub use tx::{Offload, Segment, TxFlags, TxHandle, TxLimits, TxQueue};
