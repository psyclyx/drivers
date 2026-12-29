//! # halos-rtw89
//!
//! A pure, verified, `no_std` transport for Realtek's rtw89 PCIe Wi-Fi
//! parts (RTL8852AE, RTL8852BE, RTL8851BE, RTL8852CE, RTL8922AE): the
//! hardware knowledge of Linux `drivers/net/wireless/realtek/rtw89`
//! (`pci.c`, `pci_be.c`, `pci.h`, `mac.c`, `mac_be.c`, `fw.c`, `fw.h`,
//! `ser.c`, `core.c`, the `rtw8852*.c`/`rtw8851b.c`/`rtw8922a.c` chip files
//! and the `rtw8*e.c` PCI glue) without the kernel. It is the bus transport only: the
//! buffer-descriptor rings, the interrupt registers, power-on, the
//! firmware file and its download, the H2C/C2H command channel, and
//! system error recovery. The 802.11 MAC (mac80211 glue, rate control,
//! scanning, keys, the DMAC/CMAC `sys_init`/`trx_init`, BB/RF) is the
//! caller's; data frames are opaque payload [`Segment`](hw::Segment)s.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | three `hw::regs!` maps (`AX`, `AX_V1`, `BE`) and the bit names, Linux spelling |
//! | [`wire`] | buffer descriptors and release reports, TX/FWCMD descriptors, RX descriptors, the firmware file, H2C/C2H headers; usable alone |
//! | [`ring`] | the FWCMD multi-tag window over the family crate's `realtek::ring::BdIndex` (the `wp`/`rp` arithmetic shared with rtw88) (Kani) |
//! | [`tx`] / [`fwcmd`] / [`rx`] | the data path: a TX data channel with its WD pages, the FWCMD channel, an RX channel (RXQ or RPQ) |
//! | [`irq`] | the three interrupt layouts and masks, the IRQ context's [`IrqHandle`] |
//! | [`prog`] / [`power`] / [`pcie`] | register programs as `const` tables of [`prog::Op`] and their interpreter: power on/off, PCIe pre-init tuning |
//! | [`mac`] | DLE/HFC download layout, WCPU start/stop, download handshake, SER messages, register mailbox |
//! | [`ser`] | the SER state machine as a sync value |
//! | [`ctrl`] | the async control path: [`Controller`], [`Config`], [`Timeouts`], [`Retries`] |
//! | [`chip`] / [`quirks`] | one row per chip, the PCI id table |
//! | [`error`] | the `hw::errors!` vocabulary |
//!
//! Every place Linux branches on `chip_id` or calls through a `pci_info`
//! function pointer is a field of a [`chip::ChipInfo`] row.
//!
//! ## Who owns what
//!
//! The caller implements the `halos-hw` effect traits: [`Mmio`](hw::Mmio)
//! over BAR2, [`DmaBuffer`](hw::DmaBuffer) over memory the device can
//! reach, [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for waits and logs and
//! [`Barrier`](hw::Barrier) for the data path's fences. Every mutable
//! piece of state is a value the caller owns:
//!
//! * one [`Controller<M>`](ctrl::Controller): registers, chip row,
//!   lifecycle, H2C sequence numbers, the SER machine;
//! * one [`TxRing<D, M, P>`](tx::TxRing) per TX data channel used: its
//!   descriptors and `P` WD pages;
//! * one [`FwCmdRing<D, M>`](fwcmd::FwCmdRing): the H2C channel's
//!   descriptors and buffer slots;
//! * two [`RxRing<D, M>`](rx::RxRing)s, RXQ (frames, C2H events) and RPQ
//!   (TX release reports), each with its buffers;
//! * one [`IrqHandle<M>`](irq::IrqHandle) per interrupt context;
//! * every frame's bytes: the caller maps them and hands a `Segment` to
//!   [`TxRing::transmit`](tx::TxRing::transmit), keeping the returned
//!   [`TxHandle`] until RPQ reports it.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. The rings share no state with
//! each other or the controller: each writes only its own index register.
//! Release reports arrive on RPQ and are applied to the TX ring they name
//! ([`TxRing::on_release`](tx::TxRing::on_release)); C2H events arrive on
//! RXQ and are matched to H2Cs with [`H2cTicket`]. The
//! controller methods that touch rings take them by `&mut`, so they cannot
//! race the data path. SER's ring reset is a [`ser::SerAction`] the
//! controller hands back in order.
//!
//! Memory ordering is the driver's: a doorbell (`kick`, `publish`) is
//! preceded by `Fence::DmaWrite`; reading RX buffers after a hardware index
//! is preceded by `Fence::DmaRead`; every descriptor, WD page and RX buffer
//! access is bracketed by `sync_for_device`/`sync_for_cpu`.
//!
//! ## Waiting
//!
//! Data-path methods never wait, format or take a `Duration`. Control-path
//! methods are `async fn` and yield only through `Sleep::sleep`; every
//! wait is labelled ([`Wait`]) and bounded by [`Timeouts`] with Linux's
//! values (`Timeouts::LINUX`).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `R_AX_SYS_CFG1`; writes nothing) | `rtw89_pci_probe()` → `rtw89_chip_info_setup()` (cut version) |
//! | reset | [`power_on`](ctrl::Controller::power_on), [`prepare`](ctrl::Controller::prepare) | `rtw89_mac_pwr_on()` (with `mac->reset_pwr_state()`), `rtw89_mac_partial_init()` up to the download (`pci.c`/`pci_be.c` pre-init) |
//! | configure | [`download_firmware`](ctrl::Controller::download_firmware) | `rtw89_fw_download()` |
//! | start | [`start`](ctrl::Controller::start) | `chip->ops->enable_bb_rf()`, `rtw89_pci_ops_mac_post_init_ax()`/`_be()`, `rtw89_pci_ops_start()` |
//! | stop | [`stop`](ctrl::Controller::stop) | `rtw89_core_stop()`: `rtw89_hci_stop()`, `rtw89_hci_deinit()`, `rtw89_mac_pwr_off()` |
//! | handoff | [`ser_handle`](ctrl::Controller::ser_handle) during level 1 | `rtw89_ser_notify()` → `SER_RESET_TRX_ST`/`SER_DO_HCI_ST` |
//! | recover | [`ser_handle`](ctrl::Controller::ser_handle) / [`ser_tick`](ctrl::Controller::ser_tick); [`Escalation::L2`](ser::Escalation::L2) means restart | `ser.c`, `ieee80211_restart_hw()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?     // the rtw89 id tables (None: Linux would not bind)
//!   ctrl = Controller::new(bar2, cfg)?                   // reads the cut; writes nothing
//!   fw   = request_firmware(chip.fw_name(n))             // the caller's bytes
//!
//! open:
//!   fwcmd = FwCmdRing::new(bar2', &chip.pci.dma.tx[12], chip.fwcmd, bd, slots, 256)?
//!   rxq   = RxRing::new(bar2', RxCh::Rxq, ..)?;  rpq = RxRing::new(.., RxCh::Rpq, ..)?
//!   ach0  = TxRing::<_, _, 512>::new(bar2', TxCh::Ach0, ..)?
//!   ctrl.bring_up(hal, &pci, &[fwcmd.plan(), rxq.plan(), rpq.plan(), ach0.plan()], &mut fwcmd, fw).await?
//!   irq = ctrl.irq_handle()
//!
//! interrupt (no hal, no driver state):
//!   ev = irq.take_irq()                                   // masks, reads, acks
//!   if ev.gone { the device left }
//!   ev.rxq → RX owner, ev.rpq → release owner, ev.fw_error / ev.wdt → control context
//!   after polling: irq.enable()
//!
//! transmit:   h = ach0.transmit(&wd_body, frame)?; ach0.kick(hal)
//! release:    rpq.release_reports(hal, |r| done(ring_for(r.txch).on_release(&r)))
//! receive:    rxq.poll(hal)?; while let RxNext::Buf(b) = rxq.next()? { copy out; rxq.release(&b) }; rxq.publish(hal)
//! command:    ctrl.h2c_command(hal, &mut fwcmd, &mut rxq, cat, class, func, payload, deliver).await?
//! fw error:   err = ctrl.fw_error(hal).await?; ctrl.ser_handle(hal, err, |a| ..).await?
//! close:      ctrl.stop(hal).await?; rings.reset(..)
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "rtw89";

#[cfg(test)]
extern crate std;

pub mod chip;
pub mod ctrl;
pub mod error;
pub mod fwcmd;
pub mod irq;
pub mod mac;
pub mod pcie;
pub mod power;
pub mod prog;
pub mod quirks;
pub mod regs;
pub mod ring;
pub mod rx;
pub mod ser;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use chip::{ChipId, ChipInfo, Generation, RxCh, TxCh};
pub use ctrl::{Config, Controller, H2cTicket, Recovery, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use fwcmd::FwCmdRing;
pub use irq::{Irq, IrqHandle};
pub use rx::{RxBuf, RxNext, RxRing};
pub use tx::{Channel, RingPlan, TxDone, TxHandle, TxRing};
