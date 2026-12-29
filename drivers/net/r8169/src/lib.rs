//! # halos-r8169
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
//! | [`regs`] | register map: one `hw::regs!` map (`R8169`) and `bitfield!` types, Linux names |
//! | [`wire`] | Tx/Rx descriptors and the tally counter block, usable alone |
//! | [`tx`] / [`rx`] | the data path: Tx is a `hw::DescRing` kicked through `TxPoll`; Rx is Linux's `cur_rx` ring with the buffer address shadow (`rx_buf_dma_addr[]`) |
//! | [`rss`] | RTL8127A receive side scaling: ring count, key, indirection table, `RSS_CTRL_8125`, hash decode, the MSI-X vector layout |
//! | [`irq`] | interrupt registers, event decoding, coalescing as pure functions |
//! | [`mac`] | multicast hash, receive filter, address words, link decoding |
//! | [`access`] | the indirect register windows as protocols over [`ctx::Hw`] |
//! | [`phy`] | PHY access dispatch, `ocp_base` paging, the phylib helpers |
//! | [`phy_config`] | every `*_hw_phy_config()` as a `const` table and its interpreter |
//! | [`hw_start`] | every `rtl_hw_start_*()` as a `const` table, ASPM/LTR, FIFO waits |
//! | [`fw`] | the PHY/MAC firmware format check, validator and interpreter |
//! | [`pcie`] | what the driver does to PCI configuration space |
//! | [`ctrl`] | the async control path: `Controller`, `Config`, `Timeouts`; the interrupt context's `IrqHandle` |
//! | [`chip`] | what each `mac_version` does: one behaviour row per version (quiesce, jumbo, `RxConfig`, ASPM/LTR, programs, ...) |
//! | [`quirks`] | `rtl_chip_infos`, `rtl8169_pci_tbl`, `enum mac_version` |
//! | [`ctx`] | the borrowed context of the indirect-window protocols, and the r8169 register idioms |
//! | [`error`] | the `hw::errors!` vocabulary |
//!
//! Every place Linux branches on `tp->mac_version` is a column of
//! [`chip::Chip`]: code reads `chip.quiesce`, `chip.jumbo`, `chip.rxcfg`
//! and runs one function per variant of the column, never a `match` on
//! the version. The per-version register programs are `const` tables of
//! operations (`hw_start::MacOp`, `phy_config::PhyOp`) and columns of the
//! same row.
//!
//! ## Who owns what
//!
//! The caller implements the `halos-hw` effect traits: [`Mmio`](hw::Mmio)
//! over the first memory BAR, [`DmaBuffer`](hw::DmaBuffer) over memory
//! the device can reach, [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the
//! control path's waits and logs and [`Barrier`](hw::Barrier) for the
//! data path's fences (each method asks for only what it uses); and hands configuration space in as a
//! [`PciConfig`](hw::PciConfig) where Linux touches it. Every mutable
//! piece of driver state is a value the caller owns:
//!
//! * one [`Controller<M>`](ctrl::Controller): the register handle, chip
//!   identity and behaviour row, the [`Phy`](phy::Phy) (with `ocp_base`), the `CPlusCmd`
//!   shadow, the receive filter, the link and the lifecycle state. Driven by
//!   one task (its `async fn`s hold `&mut self`).
//! * one [`TxQueue<D, M>`](tx::TxQueue): the descriptor memory and a register
//!   handle for `TxPoll`. The unit of exclusive access for transmit.
//! * one [`IrqHandle<M>`](ctrl::IrqHandle) per interrupt context: a register
//!   handle and the masks fixed at attach. `take_irq` reads, masks and
//!   acknowledges with no `hal` and no driver state, so it runs while a
//!   control operation holds the controller. With mapped MSI-X vectors
//!   (RTL8127A, `irq_nvecs >= 30`) its
//!   [`take_vector`](ctrl::IrqHandle::take_vector) is each vector's handler.
//! * one [`RxQueue<D>`](rx::RxQueue) per Rx ring ([`Controller::rx_rings`](ctrl::Controller::rx_rings):
//!   one, or up to eight with RSS on RTL8127A): the descriptor memory, the
//!   address shadow and `cur_rx`. It touches no register at all (the
//!   r8169 Rx ring has no tail); the rings share nothing, so each can live
//!   with the CPU its vector interrupts.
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
//! [`post`](rx::RxQueue::post), [`IrqHandle::take_irq`](ctrl::IrqHandle::take_irq))
//! never wait, format or take a `Duration`. Control-path methods are `async
//! fn` and yield only through [`Sleep::sleep`](hw::Sleep::sleep); every
//! wait is one of Linux's `rtl_loop_wait_*()` bounds or fixed delays, kept
//! in [`Timeouts`] (`hw::Bound`s and fixed delays, [`Timeouts::LINUX`]) and carried in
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
//! | recover | [`recover`](ctrl::Controller::recover) after `Irq::pci_error`, a Tx timeout, or [`Error::Timeout`] | `rtl_reset_work()` from `rtl_task()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?      // rtl8169_pci_tbl (None: Linux would not bind)
//!   ctrl = Controller::new(bar, cfg)?                     // identifies the chip, writes nothing
//!   ctrl.reset(hal).await?                                // rtl_init_one's hardware half
//!   mac  = ctrl.read_mac_addr(hal).await?.unwrap_or(random)
//!   ctrl.set_mac_addr(hal, mac).await?
//!   fw   = Firmware::parse(blob, ctrl.chip_info().fw_name?) // optional, as request_firmware()
//!   irq  = ctrl.irq_handle()                              // to the interrupt handler
//!
//! open:
//!   tx = TxQueue::new(tx_mem, ctrl.mmio_handle(), 256, ctrl.chip())?  // any size >= 2
//!   for each of ctrl.rx_rings() rings:                    // 1, or 2..=8 with RSS
//!     rx[i] = RxQueue::new(rx_mem[i], 256, ctrl.rx_options())?  // RxQueue::bytes(256) each
//!     rx[i].fill(hal, buffers[i].map(|b| b.bus_addr))     // one buffer per slot
//!   ctrl.up(hal, &pci, fw.as_ref(), &mut tx, &mut rx[..]).await?
//!   ctrl.reset_counters(hal, &counter_mem).await?         // rtl8169_init_counter_offsets
//!
//! interrupt (no hal, no driver state, cannot log):
//!   ev = irq.take_irq()                                   // masks + acks; ev.ours false = not us
//!   if ev.gone { the device left the bus }
//!   hand ev to the owners: pci_error / link_change to the control context,
//!   rx / tx to the queue owners
//! control context:
//!   if ev.pci_error { pcie::status_get_and_clear_errors(&pci); ctrl.recover(..).await? }
//!   if ev.link_change { ctrl.check_link(hal).await? }     // LinkEvent::Up/Down, never sleeps
//!   after polling rx/tx: irq.enable()
//! mapped MSI-X vector v (RTL8127A with RSS; Config::irq_nvecs >= 30):
//!   match irq.take_vector(v)                              // masks + acks that vector
//!     Rx(i) => poll rx[i], then irq.enable_vector(v)
//!     Tx    => reclaim, then irq.enable_vector(v)
//!     Link  => ctrl.check_link(hal) in the control context
//!
//! transmit:   h = tx.transmit(hal, segs, ctrl.tx_opts(offload, vlan)?)?; keep h
//! reclaim:    while tx.reclaim(hal, &oldest) { free it }; tx.repoll_if_pending(hal)
//! receive:    while let Some(r) = rx[i].receive(hal) { deliver buffer[r.slot] (r.rss_hash); rx[i].post(hal, r.slot, new) }
//! close:      ctrl.dump_counters(..); ctrl.down(hal, &pci, &mut tx).await?
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "r8169";

#[cfg(test)]
extern crate std;

pub mod access;
pub mod chip;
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
pub mod rss;
pub mod rx;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use chip::Chip;
pub use ctrl::{Config, Controller, Features, IrqHandle, LinkEvent, State, Timeouts};
pub use ctx::Hw;
pub use error::{Error, FwError, Invalid, Result, Unsupported, Wait};
pub use irq::{Coalesce, Irq};
pub use mac::{LinkStatus, RxMode};
pub use quirks::{DashType, MacVersion, Quirks};
pub use rss::{HashType, RxHash, VectorRole};
pub use rx::{Rx, RxLayout, RxOptions, RxQueue};
pub use tx::{Segment, TxError, TxHandle, TxQueue};
pub use wire::{RxVerdict, TxOffload, TxOpts};
