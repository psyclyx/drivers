//! # halos-mt76
//!
//! A pure, verified, `no_std` host-side transport for MediaTek mt76 PCIe
//! WiFi chips (connac2 clients MT7921, MT7922, MT7920, MT7902; the connac3
//! clients MT7925, MT7927, MT7928; the connac2 AP chips MT7915 and MT7916,
//! with their WA processor, second WFDMA engine, second PCIe function and
//! DBDC band 1): the WFDMA
//! descriptor rings of Linux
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
//! | [`ctrl`] | [`Config`]/[`Timeouts`]/[`Retries`], [`Controller`]: bring-up, the MCU channel, firmware download, reset, stop; [`IrqHandle`]; the MT7915 family's sequences (`ctrl::ap`: two engines, WA, the second function, SER) |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0 (1 MiB) and owns
//! every [`DmaBuffer`](hw::DmaBuffer):
//!
//! * a [`Controller<M, D>`](Controller) (control context): the register
//!   handle, the configuration and chip row, the lifecycle state, what was
//!   detected (chip revision, firmware versions, DBDC, the paired second
//!   function, an assert), and the MCU channel: the WM command, firmware
//!   download and (MT7915 family) WA command rings with their staging
//!   buffers, the event rings (up to three) with their event buffers, the
//!   sequence counter, the command in flight, and a 2 KiB event buffer it
//!   lends out ([`McuBuffers`], given back by `into_buffers`).
//! * a [`TxRing`] and an [`RxRing`] (data context), each with its own
//!   register handle: band 0's data rings. The frames are the caller's
//!   buffers; the driver writes descriptors pointing at them.
//! * on a DBDC chip of the MT7915 family, a [`Band1`] (band 1's data
//!   context): band 1's transmit and receive rings, built at
//!   [`Controller::band1_layout`], lent to every call that programs the
//!   rings.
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
//! | MT7915 family | `power_on`: `MT_HW_REV`, `mt7915_wfsys_reset()` (`MT_TOP_PWR_CTRL` / `MT_WF_SUBSYS_RST`), DBDC; `dma_init`: both engines; `mcu_init`: band ownership, patch, WM, WA, `FW_STATE_RDY`; [`ser`](Controller::ser); `recover` = full restart; [`pair_hif2`](Controller::pair_hif2) before `power_on` | `mt7915_pci_probe()`, `mt7915_init_hardware()`, `mt7915_dma_init()`, `mt7915_mcu_init_firmware()`, `mt7915_mac_reset_work()`, `mt7915_mac_full_reset()`, `mt7915_pci_init_hif2()` |
//! | MT7925 | as MT7921 with `MT_HW_EMI_CTL_SLPPROT_EN`, connac3 framing and remap, and firmware/driver ownership instead of band ownership in `mcu_init` and `reset` | `mt7925_pci_probe()`, `mt7925e_mcu_init()`, `mt7925e_mac_reset()` |
//! | MT7927 | as MT7925 with the combo chip's semaphore-guarded subsystem reset, its layout, prefetch and WFDMA setup, ASPM off in `init_pci` | `mt7927_wfsys_reset()`, `mt7927_dma_init()`, `mt7927_wfdma_setup()` |
//! | MT7928 | as MT7925 with its fixed map, `GLO_CFG`/`GLO_CFG_EXT0`, light DMA scheduler in `dma_init`, and `mcu_init` downloading the CBMCU patch, ROM patch, PHY RAM and WM RAM | `mt7928_dma_shdl_lite_init()`, `mt792x_load_firmware()`, `mt76_connac3_load_cb_patch()`, `mt76_connac3_load_phy_ram()` |
//! | DBDC band 1 | given to `dma_init`/`start`/`reset`/`recover`/`ser`/`stop` as a [`Band1`]: its rings programmed with the rest, `MT_INT_BAND1_RX_DONE` unmasked | `mt7915_dma_init()`'s `phy2` and `dbdc_support` queues, `mt7915_dma_start()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (PCI function in quirks::PCI_TABLE; a quirks::is_hif2() function is
//!        not a device: keep its BAR for the first function's pair_hif2):
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?        // None: not ours
//!   ctrl = Controller::new(bar0.clone(), mcu_buffers, cfg)?  // sizes: cfg.geometry.sizes()
//!   ctrl.init_pci(&pci)
//!   ctrl.pair_hif2(&hif2_bar0, index)?                    // MT7915 family with a second function
//!   l    = cfg.chip.layout
//!   tx   = TxRing::new(tx_desc_buf, bar0.clone(), l.tx_data.regs(), 2048)?
//!   rx   = RxRing::new(rx_desc_buf, bar0.clone(), l.rx_data.regs(), 1536)?
//!   fw   = Firmware::new(patch, ram)     // MT7915 family: with_wa(patch, ram, wa); MT7928: with_cb(cb, patch, phy, ram)
//!   band1 = ctrl.band1_layout().map(|l| Band1 { tx: TxRing::new(.., l.tx.regs(), ..)?,
//!                                                rx: RxRing::new(.., l.rx.regs(), ..)? })  // DBDC
//!   ctrl.start(hal, &mut tx, &mut rx, band1.as_mut(), &fw).await?   // None: band 0 only
//!   handle = ctrl.irq_handle()                               // after dma_init (band 1's bits)
//!   for b in rx_buffers { rx.post(b)?; } rx.kick(hal)
//!   // the MAC layer: ctrl.mcu(hal, Cmd::GET_NIC_CAPAB, ..), CLC, thermal, ...
//!
//! data:     tx.push(&[txwi, frame])?; tx.kick(hal); .. tx.reclaim()?
//!           while let Some(f) = rx.take(hal) { deliver(f); rx.post(buf)?; } rx.kick(hal)
//! interrupt: irq = handle.take_irq(); w = ctrl.on_irq(irq); drain what w names; handle.rearm()
//!            (w.rx_band1: band1.rx; band 1's transmit-free events come out of ctrl.poll_mcu)
//! errors:   match ctrl.escalation(&e) { Escalation::Reset => ctrl.recover(hal, &mut tx, &mut rx, band1.as_mut(), &fw).await?, .. }
//!           Escalation::FullRestart => ctrl.recover(..)   Escalation::Ser { mcu_cmd } => ctrl.ser(hal, &mut tx, &mut rx, band1.as_mut(), mcu_cmd)
//! ```
//!
//! ## Not implemented
//!
//! WED (band 1 through WED too); SDIO and USB;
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

pub use chip::{Band1Layout, Caps, Chip, Family};
pub use ctrl::{
    Config, Controller, Detected, Escalation, Firmware, Geometry, Inbound, Irq, IrqHandle,
    McuBuffers, Pending, Recovery, Retries, State, Timeouts, Work, escalation,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use queue::{Band1, EventRing, McuRing, Reclaimed, RingState, RxFrag, RxRing, TxRing, TxToken};
pub use wire::mcu::Cmd;
