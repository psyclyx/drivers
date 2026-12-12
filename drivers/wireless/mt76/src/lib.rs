//! # pure-mt76
//!
//! A pure, verified, `no_std` host-side transport for MediaTek connac2
//! PCIe WiFi chips (MT7921, MT7922, MT7920, MT7902; MT7915/MT7916 as
//! rows): the WFDMA descriptor rings of Linux
//! `drivers/net/wireless/mediatek/mt76/dma.c`, the MCU command channel
//! of `mt76_connac_mcu.c`/`mcu.c`, ROM patch and RAM firmware download,
//! power ownership, the WiFi subsystem and WPDMA resets of
//! `mt792x_dma.c`/`mt792x_core.c`/`mt7921/pci*.c`, and the interrupt
//! split, without the kernel: no mac80211, no NAPI, no workqueues, no
//! page pool, no WED.
//!
//! It is the layer an 802.11 MAC (mt7921's `main.c`/`mac.c`, out of scope)
//! talks through: frames are opaque [`Segment`](hw::Segment)s on the data
//! rings, commands opaque payloads on the MCU channel.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the BAR0 map (`MT_WFDMA0_*`, ring blocks, `MT_CONN_ON_*`, `MT_HIF_REMAP_L1`) with Linux's names; chip-space addresses |
//! | [`remap`] | chip address → BAR offset: the fixed map and the L1 window (`__mt7921_reg_addr()`), pure |
//! | [`wire`] | the descriptor, MCU command/event framing, ROM patch and RAM file formats, core dumps; pure, usable alone |
//! | [`chip`] | per-chip rows: ring layout, interrupt map, prefetch, firmware names, response parser, timeouts |
//! | [`quirks`] | the PCI tables → rows |
//! | [`queue`] | [`TxRing`], [`RxRing`] (data, caller buffers), [`McuRing`], [`EventRing`] (MCU, ring-owned buffers) |
//! | [`ctrl`] | [`Config`]/[`Timeouts`]/[`Retries`], [`Controller`]: bring-up, the MCU channel, firmware download, reset, stop; [`IrqHandle`] |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0 (1 MiB) and owns
//! every [`DmaBuffer`](hw::DmaBuffer):
//!
//! * a [`Controller<M, D>`](Controller) (control context): the register
//!   handle, the configuration and chip row, the lifecycle state, what was
//!   detected (chip revision, firmware versions, an assert), and the MCU
//!   channel: the WM command and firmware download rings with their
//!   staging buffers, the two event rings with their event buffers, the
//!   sequence counter, the command in flight, and a 2 KiB event buffer it
//!   lends out ([`McuBuffers`], given back by `into_buffers`).
//! * a [`TxRing`] and an [`RxRing`] (data context), each with its own
//!   register handle: band 0's data rings. The frames are the caller's
//!   buffers; the driver writes descriptors pointing at them.
//! * an [`IrqHandle`] (`Clone`) for an interrupt context.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Linux serialises MCU commands
//! with `mcu.mutex` and lets NAPI own each ring; here `&mut Controller`
//! is the command channel's exclusion and `&mut TxRing`/`&mut RxRing` the
//! rings'. Bring-up, reset and stop borrow the data rings (Linux disables
//! NAPI for them). The IRQ context only masks, reads and acknowledges
//! ([`IrqHandle::take_irq`]); the owner asks [`Controller::on_irq`] what to
//! poll, drains, and [`IrqHandle::rearm`]s.
//!
//! ## Waiting
//!
//! [`Controller::submit_mcu`], [`Controller::poll_mcu`] and every ring
//! method never wait and never log. The `async fn`s
//! ([`power_on`](Controller::power_on), [`dma_init`](Controller::dma_init),
//! [`mcu_init`](Controller::mcu_init), [`start`](Controller::start),
//! [`mcu`](Controller::mcu), [`load_patch`](Controller::load_patch),
//! [`load_ram`](Controller::load_ram), [`reset`](Controller::reset),
//! [`recover`](Controller::recover), [`reinit_if_needed`](Controller::reinit_if_needed),
//! [`stop`](Controller::stop)) wait only through `hw::wait` with a
//! [`Wait`] label and a bound from [`Timeouts`] (Linux's values in
//! [`Timeouts::LINUX`]). An MCU wait hands every event that is not its
//! answer to a `deliver` handler as it is read.
//!
//! ## Driving the command channel without an executor
//!
//! ```text
//! let p = ctrl.submit_mcu(&hal, Cmd::REG_READ, &req, true)?;   // queued, doorbell rung
//! loop {                                                       // the caller's loop (timer, or after take_irq)
//!     while let Some(ib) = ctrl.poll_mcu(&hal)? { match ib {
//!         Inbound::Response { value, event, .. } => return value,   // the answer to `p`
//!         Inbound::Coredump(frag) => { dump.push(frag); }           // fw_assert: reset when done
//!         other => mac.handle(other),                               // unsolicited events, packets
//!     } }
//! }
//! ```
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (no I/O); [`Config::for_pci`] | `mt7921_pci_probe()`: the id table, `mt76_mmio_init()` |
//! | handoff | [`Controller::init_pci`]; [`Controller::power_on`]: firmware/driver ownership, chip id, `mt792x_wfsys_reset()` | `pcim_enable_device()`, `pci_set_master()`, `mt792xe_mcu_fw_pmctrl()`, `__mt792xe_mcu_drv_pmctrl()` |
//! | reset | inside `power_on` (WiFi subsystem) and [`reset`](Controller::reset) (WPDMA) | `mt792x_wfsys_reset()`, `mt792x_wpdma_reset()` |
//! | configure | [`Controller::dma_init`]: engines off, rings programmed, engines on | `mt7921_dma_init()`, `mt792x_dma_enable()` |
//! | start | [`Controller::mcu_init`]: band ownership, ROM patch, RAM code, `FW_N9_RDY` ([`State::Running`]) | `mt7921e_mcu_init()`, `mt792x_load_firmware()` |
//! | stop | [`Controller::stop`] | `mt7921e_unregister_device()`: `mt792x_dma_cleanup()`, `mt792x_wfsys_reset()` |
//! | recover | the [`Escalation`] of an error: [`reset`](Controller::reset) / [`recover`](Controller::recover) (10 tries), [`reinit_if_needed`](Controller::reinit_if_needed) | `mt792x_reset()` → `mt7921_mac_reset_work()` → `mt7921e_mac_reset()`; `mt792x_wpdma_reinit_cond()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (PCI function in mt7921_pci_device_table):
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?        // None: not ours
//!   ctrl = Controller::new(bar0.clone(), mcu_buffers, cfg)?  // sizes: cfg.geometry.sizes()
//!   ctrl.init_pci(&pci)
//!   l    = cfg.chip.layout
//!   tx   = TxRing::new(tx_desc_buf, bar0.clone(), l.tx_data.regs(), 2048)?
//!   rx   = RxRing::new(rx_desc_buf, bar0.clone(), l.rx_data.regs(), 1536)?
//!   ctrl.start(hal, &mut tx, &mut rx, &Firmware { patch, ram }).await?
//!   for b in rx_buffers { rx.post(b)?; } rx.kick(hal)
//!   // the MAC layer: ctrl.mcu(hal, Cmd::GET_NIC_CAPAB, ..), CLC, thermal, ...
//!
//! data:     tx.push(&[txwi, frame])?; tx.kick(hal); .. tx.reclaim()?
//!           while let Some(f) = rx.take(hal) { deliver(f); rx.post(buf)?; } rx.kick(hal)
//! interrupt: irq = handle.take_irq(); w = ctrl.on_irq(irq); drain what w names; handle.rearm()
//! errors:   match ctrl.escalation(&e) { Escalation::Reset => ctrl.recover(hal, &mut tx, &mut rx, &fw).await?, .. }
//! ```
//!
//! ## Not implemented
//!
//! The MT7915/MT7916 bring-up (two WFDMAs, `hif2`, WED) beyond their rows;
//! MT7925 and later (connac3 unified-command framing); SDIO and USB;
//! the MAC layer's commands and events; runtime power save (`pm` work)
//! beyond [`reinit_if_needed`](Controller::reinit_if_needed); WED/RRO
//! queues; multi-buffer receive frames on the event rings. See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "mt76";

#[cfg(test)]
extern crate std;

pub mod chip;
pub mod ctrl;
pub mod error;
pub mod queue;
pub mod quirks;
pub mod regs;
pub mod remap;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use chip::{Caps, Chip, Family};
pub use ctrl::{
    Config, Controller, Detected, Escalation, Firmware, Geometry, Inbound, Irq, IrqHandle,
    McuBuffers, Pending, Recovery, Retries, State, Timeouts, Work, escalation,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use queue::{EventRing, McuRing, Reclaimed, RingState, RxFrag, RxRing, TxRing, TxToken};
pub use wire::mcu::Cmd;
