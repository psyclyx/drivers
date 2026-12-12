//! # pure-tg3
//!
//! A pure, verified, `no_std` driver for the Broadcom Tigon3 Ethernet
//! family (BCM5705, 5750/5751/5752/5721, 5754/5755/5787, 5784/5764,
//! 5761/5723, 5717/5718, 5719, 5720, 57765/57766/57785, 5762/5725/5727):
//! the hardware knowledge of Linux `drivers/net/ethernet/broadcom/tg3.c`
//! and `tg3.h` without the kernel. Chip identification and the family
//! flag ladder, the bootcode handshake, the chip reset and its quirks,
//! NVRAM, the APE locks, the copper PHY, the status block and the
//! producer/consumer rings, the TSO and checksum descriptor encodings and
//! the statistics come from Linux and are cited where used; nothing of
//! Linux's structure (napi, `struct tg3`'s 80-flag bitmap, `tg3_flag()`,
//! the `read32`/`write32` method pointers, workqueues, `sk_buff`,
//! `dma_map_*`) is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the BAR0 map (`TG3`) and the APE's BAR2 map (`TG3_APE`) with `hw::regs!`, Linux names; NIC SRAM offsets and magic values |
//! | [`wire`] | send/receive BDs, TSO/checksum encodings and DMA-bug tests, the status block, statistics, NVRAM part decoders and image layout; usable alone |
//! | [`chip`] | `tg3_detect_asic_rev()` and the flag ladder as one row per ASIC ([`chip::ASICS`]) resolved with the revision exceptions into a [`Chip`] |
//! | [`quirks`] | `tg3_pci_tbl` and `subsys_id_to_phy_id` |
//! | [`ring`] | ring index arithmetic shared by the data path and the proofs |
//! | [`tx`] / [`rx`] | the data path: the host send ring; the standard producer ring with the receive return ring |
//! | [`status`] | the status block the poll owner reads |
//! | [`irq`] | the interrupt context's handle |
//! | [`ctx`] | the borrowed control-path context: `tw32_f`, the NIC SRAM window |
//! | [`ape`] | the APE's locks, events and driver state |
//! | [`fw`] | the bootcode handshake (`tg3_poll_fw()`, the firmware mailboxes, ASF pause) |
//! | [`nvram`] | NVRAM arbitration, reads, `tg3_nvram_init()` |
//! | [`phy`] | MDIO, the Broadcom shadow/DSP registers, PHY reset, autonegotiation, EEE |
//! | [`mac`] | the mode words of `tg3_reset_hw()` as pure functions; coalescing; the multicast hash |
//! | [`ctrl`] | the async control path: [`Controller`], [`Config`], [`Timeouts`], [`Detected`] |
//! | [`error`] | the `hw::errors!` vocabulary |
//!
//! Where Linux tests `tg3_flag(tp, 57765_PLUS)` or `tg3_asic_rev(tp) ==
//! ASIC_REV_5719 && tg3_chip_rev_id(tp) != CHIPREV_ID_5719_A0`, the code
//! here reads a column of the [`Chip`] resolved at attach (`chip.class`,
//! `chip.tso`, `chip.jumbo_bdflag`, `chip.rings`, `chip.stats_attn`, ...).
//! What only the running chip can say (ASF/APE enabled by the bootcode,
//! PCI Express, a 5788 board) is [`Detected`].
//!
//! ## Who owns what
//!
//! The caller implements the `pure-hw` effect traits: [`Mmio`](hw::Mmio)
//! over BAR0 (and BAR2 when the bootcode enables the APE),
//! [`DmaBuffer`](hw::DmaBuffer) over memory the device can reach,
//! [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the control path,
//! [`Barrier`](hw::Barrier) for the data path, and a
//! [`PciConfig`](hw::PciConfig) where Linux touches configuration space.
//! Every piece of mutable state is a value the caller owns:
//!
//! * one [`Controller<M>`](ctrl::Controller): register handles, the
//!   resolved [`Chip`], [`Detected`], the PHY, the register shadows, the
//!   link, the station address, the lifecycle state. One task drives it.
//! * one [`StatusBlock<D>`](status::StatusBlock): the memory the chip
//!   reports into. Its owner (the poll context) reads a
//!   [`Status`] snapshot and hands its fields to the queues.
//! * one [`TxQueue<D, M>`](tx::TxQueue): the send ring and a register
//!   handle for its mailbox. Completion takes the snapshot's `tx_consumer`.
//! * one [`RxQueue<D, M>`](rx::RxQueue): the standard ring and the return
//!   ring and a register handle for their two mailboxes. Receive takes
//!   the snapshot's `rx_producer`.
//! * one [`IrqHandle<M>`](irq::IrqHandle) per interrupt context: a
//!   register handle and two values fixed at attach.
//! * every frame buffer: the caller maps it and hands in bus addresses;
//!   the driver never touches payload.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes `&mut
//! self`. The [`TxQueue`], the [`RxQueue`] and the [`StatusBlock`] share
//! no state with each other or with the [`Controller`] (the snapshot is
//! plain data), so they may live in different contexts; the controller
//! methods that program or reset them ([`up`](ctrl::Controller::up),
//! [`recover`](ctrl::Controller::recover)) take them by reference and so
//! cannot race them. The [`IrqHandle`] writes only the interrupt mailbox
//! (and `MISC_HOST_CTRL` in `disable`).
//!
//! Memory ordering is the driver's: the send and standard-ring mailboxes
//! are stored after a [`Fence::DmaWrite`](hw::Fence) (Linux: "Sync BD data
//! before updating mailbox", `wmb()`), the status block's tag is read
//! before a [`Fence::DmaRead`](hw::Fence) and its indices after (Linux
//! `tg3_poll()`'s `rmb()`), a return BD is read after another (`tg3_rx()`:
//! "order the read of hw_idx and the read of the opaque cookie"), and
//! every DMA access is bracketed by `DmaBuffer::sync_for_*`.
//!
//! ## Waiting
//!
//! Data-path methods ([`TxQueue::transmit`](tx::TxQueue::transmit),
//! [`complete`](tx::TxQueue::complete), [`RxQueue::receive`](rx::RxQueue::receive),
//! [`post`](rx::RxQueue::post), [`finish`](rx::RxQueue::finish),
//! [`StatusBlock::read`](status::StatusBlock::read),
//! [`IrqHandle::take_irq`](irq::IrqHandle::take_irq)) never wait, format or
//! take a `Duration`. Control-path methods are `async fn`, yield only
//! through [`Sleep::sleep`](hw::Sleep::sleep), and every wait is one of
//! Linux's loops written as a labelled `hw::wait` with its bound in
//! [`Timeouts`] ([`Timeouts::LINUX`]).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `MISC_HOST_CTRL` and the product-id register; writes nothing), [`init_pci`](ctrl::Controller::init_pci) | `tg3_init_one()` to `tg3_detect_asic_rev()`; `tg3_get_invariants()`'s configuration-space half |
//! | handoff | [`probe`](ctrl::Controller::probe) (bootcode configuration, APE, NVRAM, PHY), [`read_mac_addr`](ctrl::Controller::read_mac_addr) | `tg3_get_invariants()`, `tg3_phy_probe()`, `tg3_get_device_address()`, `tg3_init_one()`'s halt and DMA control |
//! | reset | [`reset`](ctrl::Controller::reset) | `tg3_halt()` / `tg3_chip_reset()` |
//! | configure | inside [`up`](ctrl::Controller::up) | `tg3_init_hw()` / `tg3_reset_hw()` |
//! | start | [`up`](ctrl::Controller::up) | `tg3_start()` (from `tg3_open()`) |
//! | stop | [`down`](ctrl::Controller::down) | `tg3_stop()`, the APE half of `tg3_power_down_prepare()` |
//! | recover | [`recover`](ctrl::Controller::recover) after [`process_error`](ctrl::Controller::process_error), a transmit timeout, or [`Error::Timeout`] | `tg3_reset_task()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?       // tg3_pci_tbl (None: Linux would not bind)
//!   ctrl = Controller::new(bar0, Some(bar2), cfg)?         // identifies the chip, writes nothing
//!   ctrl.init_pci(&pci)?                                   // MISC_HOST_CTRL, PCIe, CLKREQ
//!   ctrl.probe(hal, &pci).await?                           // bootcode config, APE, NVRAM, PHY
//!   mac = ctrl.read_mac_addr(hal).await?.unwrap_or(random)
//!   ctrl.set_mac_addr(mac)
//!   irq = ctrl.irq_handle()                                // to the interrupt handler
//!
//! open:
//!   status = StatusBlock::new(sb_mem)?
//!   tx = ctrl.tx_queue(tx_mem)?                            // TxQueue::BYTES
//!   rx = ctrl.rx_queue(std_mem, ret_mem)?                  // RxQueue::std_bytes/ret_bytes(chip.rings)
//!   rx.fill(buffers.map(|b| b.bus_addr))                   // cfg.rx_pending of them
//!   ctrl.up(hal, &pci, &mut status, &mut tx, &mut rx).await?
//!
//! interrupt (no hal, no driver state, cannot log):
//!   ev = irq.take_irq()            // INTx; irq.take_msi() for MSI
//!   if ev.gone { the device left }  if ev.ours { schedule the poll }
//!
//! poll:
//!   s = status.read(hal)                                   // tag, fence, indices
//!   if s.error() { control: ctrl.process_error()? else ctrl.recover(..) }
//!   if s.link_changed() { status.ack_link_change(); control: ctrl.check_link(hal, &pci) }
//!   tx.complete(s.tx_consumer); while oldest handle h: tx.done(&h) { free it }
//!   while let Some(r) = rx.receive(hal, s.rx_producer) { deliver r; rx.post(hal, buffer) }
//!   rx.finish(hal)
//!   irq.enable(s.tag)                                      // tg3_int_reenable()
//!
//! transmit:  h = tx.transmit(hal, segs, ctrl.tx_opts(offload, vlan, len)?)?; keep h
//! timer:     next = ctrl.tick(hal, &mut stats).await?      // once a second
//! close:     ctrl.down(hal, &pci).await?
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "tg3";

#[cfg(test)]
extern crate std;

pub mod ape;
pub mod chip;
pub mod ctrl;
pub mod ctx;
pub mod error;
pub mod fw;
pub mod irq;
pub mod mac;
pub mod nvram;
pub mod phy;
pub mod quirks;
pub mod regs;
pub mod ring;
pub mod rx;
pub mod status;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ape::ResetKind;
pub use chip::{Asic, Chip, ChipRevId};
pub use ctrl::{Config, Controller, Detected, IrqMode, LinkEvent, RxFilter, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Irq, IrqHandle};
pub use quirks::Quirks;
pub use rx::{Rx, RxQueue};
pub use status::StatusBlock;
pub use tx::{Segment, TxError, TxHandle, TxQueue};
pub use wire::{RxVerdict, Status, TxOffload, TxOpts};
