//! # pure-r8169
//!
//! A pure, verified, `no_std` driver for the Realtek RTL8169/8110,
//! RTL8168/8111, RTL8101/8102/8103/8105/8106/8107, RTL8125/8126/8127
//! Ethernet family: the hardware knowledge of Linux
//! `drivers/net/ethernet/realtek/r8169_main.c`, `r8169_phy_config.c` and
//! `r8169_firmware.c` without the kernel. Chip identification, the
//! per-version `rtl_hw_start_*()` and `*_hw_phy_config()` programs, the
//! indirect register windows (ERI, MAC/GPHY OCP, EPHY, CSI, e-fuse,
//! PHYAR), the PHY firmware interpreter, descriptor formats, interrupt
//! and coalescing encodings, ASPM/LTR policy and every timeout come from
//! Linux and are cited where used; nothing of Linux's structure (napi,
//! phylink, `netdev_ops`, `sk_buff`, `dma_map_*`, workqueues, `struct
//! rtl8169_private`) is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | register map: `Reg` consts and `bitfield!` types, Linux names |
//! | [`wire`] | Tx/Rx descriptors and the tally counter block, usable alone |
//! | [`tx`] / [`rx`] | the data path: Tx is a `hw::DescRing` kicked through `TxPoll`; Rx is Linux's `cur_rx` ring |
//! | [`irq`] | interrupt registers, event decoding, coalescing as pure functions |
//! | [`mac`] | multicast hash, receive filter, address words, link decoding |
//! | [`access`] | the indirect register windows as protocols over [`ctx::Hw`] |
//! | [`phy`] | PHY access dispatch, `ocp_base` paging, the phylib helpers |
//! | [`phy_config`] | every `*_hw_phy_config()` as a `const` table and its interpreter |
//! | [`hw_start`] | every `rtl_hw_start_*()` as a `const` table, ASPM/LTR, FIFO waits |
//! | [`fw`] | the PHY/MAC firmware format check, validator and interpreter |
//! | [`pcie`] | what the driver does to PCI configuration space |
//! | [`ctrl`] | the async control path: `Controller`, `Config`, `Timeouts` |
//! | [`quirks`] | `rtl_chip_infos`, `rtl8169_pci_tbl`, `enum mac_version` and the family predicates |
//! | [`hw`] | the borrowed register/time context and [`Timeouts`] |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements three traits from `pure-hw`: [`Mmio`](hw::Mmio)
//! over the first memory BAR, [`DmaBuffer`](hw::DmaBuffer) over memory
//! the device can reach, and [`Hal`](hw::Hal) for the clock, sleeping,
//! barriers and logging; and hands configuration space in as a
//! [`PciConfig`](hw::PciConfig) where Linux touches it. Every mutable
//! piece of driver state is a value the caller owns:
//!
//! * one [`Controller<H>`](ctrl::Controller): the register handle, chip
//!   identity, the [`Phy`](phy::Phy) (with `ocp_base`), the `CPlusCmd`
//!   shadow, the receive filter, the link and the lifecycle state. Driven by
//!   one task (its `async fn`s hold `&mut self`).
//! * one [`TxQueue<H>`](tx::TxQueue): the descriptor memory and a register
//!   handle for `TxPoll`. The unit of exclusive access for transmit.
//! * one [`RxQueue<D>`](rx::RxQueue): the descriptor memory and `cur_rx`.
//!   It touches no register at all (the r8169 Rx ring has no tail).
//! * every frame buffer: the caller maps it and hands in a `BusAddr`
//!   ([`Segment`], [`RxQueue::post`]), and
//!   keeps the [`TxHandle`] of each transmit until
//!   [`reclaim`](tx::TxQueue::reclaim) says the device is done. The driver
//!   never reads or writes payload.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. The caller may use the `TxQueue` and the
//! `RxQueue` concurrently with each other and with the controller's
//! interrupt/link handling: they share no state and the only register the
//! data path writes is `TxPoll`. The controller methods that reset or
//! program the rings ([`up`](ctrl::Controller::up),
//! [`recover`](ctrl::Controller::recover), [`cleanup`](ctrl::Controller::cleanup),
//! [`down`](ctrl::Controller::down), [`hw_start`](ctrl::Controller::hw_start))
//! take the queues by reference and so cannot race them.
//!
//! Memory ordering is the driver's: a Tx descriptor's `DescOwn | FirstFrag`
//! is stored after a [`Fence::DmaWrite`](hw::Fence) (Linux `dma_wmb()`),
//! the `TxPoll` store after another (`writel()`), an Rx descriptor's
//! `DescOwn` after one, and every descriptor read after `DescOwn` is seen
//! clear is preceded by `Fence::DmaRead` (`dma_rmb()`), with
//! `DmaBuffer::sync_for_*` around the accesses.
//!
//! ## Waiting
//!
//! Data-path methods ([`TxQueue::transmit`](tx::TxQueue::transmit),
//! [`reclaim`](tx::TxQueue::reclaim), [`RxQueue::receive`](rx::RxQueue::receive),
//! [`post`](rx::RxQueue::post), [`Controller::handle_irq`](ctrl::Controller::handle_irq))
//! never wait, format or take a `Duration`. Control-path methods are `async
//! fn` and yield only through [`Sleep::sleep`](hw::Sleep::sleep); every
//! wait is one of Linux's `rtl_loop_wait_*()` bounds or fixed delays, kept
//! in [`Timeouts`] ([`Timeouts::LINUX`]) and carried in
//! [`Config::timeouts`](ctrl::Config::timeouts).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `TxConfig`, `TX_CONFIG_V2`, `CPlusCmd`; writes nothing) | `rtl_init_one()` up to `rtl8169_get_chip_version()` |
//! | handoff | [`driver_start`](ctrl::Controller::driver_start) / [`driver_stop`](ctrl::Controller::driver_stop) (tell DASH firmware who drives the NIC) | `rtl8168_driver_start()` / `rtl8168_driver_stop()` |
//! | reset | [`reset`](ctrl::Controller::reset) | `rtl_init_one()`: `rtl_init_rxcfg`, `rtl8169_irq_mask_and_ack`, `rtl_hw_initialize`, `rtl_hw_reset` |
//! | configure | [`init_phy`](ctrl::Controller::init_phy), [`hw_start`](ctrl::Controller::hw_start) | `rtl8169_init_phy()`, `rtl_hw_start()` |
//! | start | [`up`](ctrl::Controller::up) | `rtl8169_up()` (from `rtl_open()`) |
//! | stop | [`down`](ctrl::Controller::down) | `rtl8169_down()` |
//! | recover | [`recover`](ctrl::Controller::recover) after `IrqEvents::pci_error`, a Tx timeout, or [`Error::Timeout`] | `rtl_reset_work()` from `rtl_task()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci_config(&pci)?                  // rtl8169_pci_tbl; or for_pci(id, subsystem)
//!   ctrl = Controller::new(bar, cfg)?                     // identifies the chip, writes nothing
//!   ctrl.reset(hal).await?                                // rtl_init_one's hardware half
//!   mac  = ctrl.read_mac_addr(hal).await?.unwrap_or(random)
//!   ctrl.set_mac_addr(hal, mac).await?
//!   fw   = Firmware::parse(blob, ctrl.chip().fw_name?)    // optional, as request_firmware()
//!
//! open:
//!   tx = TxQueue::new(tx_mem, ctrl.mmio_handle(), 256, ctrl.mac_version())?
//!   rx = RxQueue::new(rx_mem, 256, ctrl.rx_options())?
//!   rx.fill(hal, buffers.map(|b| b.bus_addr))            // one buffer per slot
//!   ctrl.up(hal, &pci, fw.as_ref(), &mut tx, &mut rx).await?
//!   ctrl.reset_counters(hal, &counter_mem).await?         // rtl8169_init_counter_offsets
//!
//! interrupt:
//!   ev = ctrl.handle_irq(hal)?                            // masks + acks; ev.ours false = not us
//!   if ev.pci_error { pcie::status_get_and_clear_errors(&pci); ctrl.recover(..) }
//!   if ev.link_change { ctrl.check_link(hal).await? }     // LinkEvent::Up/Down
//!   poll rx/tx, then ctrl.irq_enable(hal)
//!
//! transmit:   h = tx.transmit(hal, segs, ctrl.tx_opts(offload, vlan)?)?; keep h
//! reclaim:    while tx.reclaim(hal, &oldest) { free it }; tx.repoll_if_pending(hal)
//! receive:    while let Some(r) = rx.receive(hal) { deliver buffer[r.slot]; rx.post(hal, r.slot, new) }
//! close:      ctrl.dump_counters(..); ctrl.down(hal, &pci, &mut tx).await?
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "r8169";

#[cfg(test)]
extern crate std;

pub mod access;
pub mod ctrl;
pub mod ctx;
pub mod error;
pub mod fw;
pub mod hw_start;
pub mod irq;
pub mod mac;
pub mod pcie;
pub mod phy;
pub mod phy_config;
pub mod quirks;
pub mod regs;
pub mod rx;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, Features, LinkEvent, State};
pub use ctx::{Hw, Timeouts};
pub use error::{Error, Invalid, Wait};
pub use hw::PciId;
pub use irq::{Coalesce, IrqEvents};
pub use mac::{Duplex, LinkStatus, RxMode, Speed};
pub use quirks::{DashType, MacVersion, Quirks};
pub use rx::{Rx, RxOptions, RxQueue};
pub use tx::{Segment, TxError, TxHandle, TxQueue};
pub use wire::{RxVerdict, TxOffload, TxOpts};
