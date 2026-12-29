//! # halos-rtw88
//!
//! A pure, verified, `no_std` transport for Realtek's rtw88 PCIe Wi-Fi
//! parts (RTL8822BE, RTL8822CE, RTL8821CE, RTL8723DE, RTL8814AE): the
//! hardware knowledge of Linux `drivers/net/wireless/realtek/rtw88`
//! (`pci.c`, `pci.h`, `mac.c`, `fw.c`, `fw.h`, `efuse.c`, `main.c`,
//! `ps.c`, `tx.c`/`tx.h`, `rx.c`/`rx.h`, `reg.h`, the chip files'
//! `rtw_chip_info` rows and power sequences, and the `rtw8*e.c` PCI glue)
//! without the kernel. It is the bus transport only: power sequences, the
//! e-fuse, the firmware file and its download, the H2C/C2H command channel,
//! the TX FIFO layout and queue mapping, the buffer-descriptor rings, the
//! interrupt registers, LPS deep power-mode handshakes and firmware-crash
//! recovery. The 802.11 MAC (mac80211 glue, the chips' `mac_init` protocol
//! registers, BB/RF tables and calibration, rate control, coex, keys) is
//! the caller's; data frames are opaque payload [`Segment`](hw::Segment)s.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the `hw::regs!` map ([`regs::RTW88`]) and the bit names, Linux spelling |
//! | [`wire`] | buffer descriptors, TX/RX packet descriptors, the firmware file, H2C/C2H, the e-fuse map; usable alone |
//! | `realtek::ring` | the `wp`/`rp` index arithmetic of a BD ring, shared with rtw89 (the family crate, Kani) |
//! | [`fifo`] | the TX FIFO reserved-page layout, page counts, queue mapping (Kani) |
//! | [`queue`] | the TX queues, their registers and interrupt bits |
//! | [`tx`] / [`rx`] / [`rsvd`] | the data path: a TX queue's ring, the RX ring, the beacon queue as reserved-page writer |
//! | [`irq`] | the interrupt masks and the IRQ context's [`IrqHandle`] |
//! | [`power`] / [`seq`] | power sequences as Linux's tables and their interpreter |
//! | [`pcie`] | the PCIe PHY (MDIO/DBI) and link power |
//! | [`fwdl`] | the firmware download plan and its register steps |
//! | [`ctrl`] | the async control path: [`Controller`], [`Config`], [`Timeouts`], [`Retries`], [`Recovery`] |
//! | [`chip`] / [`quirks`] | one row per chip, the PCI id table, the DMI quirks |
//! | [`error`] | the `hw::errors!` vocabulary |
//!
//! Every place Linux's transport branches on `chip->id`, `wlan_cpu` or a
//! chip op pointer is a field of a [`chip::ChipInfo`] row.
//!
//! ## Who owns what
//!
//! The caller implements the `halos-hw` effect traits: [`Mmio`](hw::Mmio)
//! over BAR2, [`DmaBuffer`](hw::DmaBuffer) over memory the device can reach
//! with 32-bit addresses, [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for
//! waits and logs and [`Barrier`](hw::Barrier) for the data path's fences.
//! Every mutable piece of state is a value the caller owns:
//!
//! * one [`Controller<M>`](ctrl::Controller): registers, chip row,
//!   lifecycle, H2C mailbox and sequence counters, the ring layout it
//!   last programmed, what it detected (e-fuse, hardware features, link);
//! * one [`TxRing<D, M>`](tx::TxRing) per TX queue used (data queues, MGMT,
//!   HI0, and on 3081 parts the H2C queue): descriptors and
//!   packet-descriptor slots;
//! * one [`RsvdPage<D>`](rsvd::RsvdPage): the beacon queue's descriptor and
//!   packet buffer (firmware download, reserved pages);
//! * one [`RxRing<D, M>`](rx::RxRing): descriptors and one buffer each;
//!   frames and C2H events share it;
//! * one [`IrqHandle<M>`](irq::IrqHandle) per interrupt context;
//! * every frame's bytes: the caller maps them and hands a `Segment` to
//!   [`TxRing::transmit`](tx::TxRing::transmit), keeping its own record of
//!   the slot until [`TxRing::reclaim`](tx::TxRing::reclaim) reports it.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. The rings share no state with
//! each other or the controller: each writes only its own index register.
//! Controller methods that send through a ring take it by `&mut`, so they
//! cannot race the data path. Linux's `irq_lock` orders a TX kick against
//! LPS deep: the caller leaves deep power save
//! ([`Controller::deep_ps`](ctrl::Controller::deep_ps)) before kicking
//! unless the firmware wakes for TX
//! ([`Controller::tx_wakes`](ctrl::Controller::tx_wakes)).
//!
//! Memory ordering is the driver's: a doorbell (`kick`, `publish`, the
//! beacon-queue `BCN_WORK` flag, ring programming) is preceded by
//! `Fence::DmaWrite`; reading RX buffers after the device index by
//! `Fence::DmaRead`; every descriptor and buffer access is bracketed by
//! `sync_for_device`/`sync_for_cpu`.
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
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `REG_SYS_CFG1`; writes nothing) | `rtw_pci_probe()` → `rtw_chip_parameter_setup()` |
//! | handoff | [`probe`](ctrl::Controller::probe), [`init_pci`](ctrl::Controller::init_pci) | `rtw_chip_efuse_info_setup()` (power on, firmware, e-fuse, feature report, power off), `rtw_pci_phy_cfg()` |
//! | reset | [`setup`](ctrl::Controller::setup), [`power_on`](ctrl::Controller::power_on) | `rtw_hci_setup()`, `rtw_mac_power_on()` |
//! | configure | [`download_firmware`](ctrl::Controller::download_firmware), [`init_trx`](ctrl::Controller::init_trx), [`init_drv_info`](ctrl::Controller::init_drv_info) | `rtw_download_firmware()`, `rtw_mac_init()` |
//! | start | [`start`](ctrl::Controller::start) (all of it: [`bring_up`](ctrl::Controller::bring_up)) | `rtw_hci_start()`, `rtw_fw_send_general_info()`, `rtw_fw_send_phydm_info()` |
//! | stop | [`stop`](ctrl::Controller::stop) | `rtw_power_off()`: `rtw_pci_stop()`, `rtw_mac_power_off()` |
//! | recover | [`on_c2h_cmd`](ctrl::Controller::on_c2h_cmd), [`on_slot_reset`](ctrl::Controller::on_slot_reset) → [`Escalation::Restart`]; [`power_mode`](ctrl::Controller::power_mode) → [`Recovery::lps_ack`](ctrl::Recovery::lps_ack) | `rtw_fw_c2h_cmd_isr()`, `rtw_pci_io_slot_reset()` → `rtw_fw_recovery()` → `ieee80211_restart_hw()`; `rtw_power_mode_change()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg   = Config::for_pci(PciKey::read_from(&pci))?    // the rtw88 id tables (None: Linux would not bind)
//!   cfg.quirks |= quirks::dmi_quirks(&dmi) | quirks::rx_no_aspm(cfg.chip, bridge_vendor)
//!   ctrl  = Controller::new(bar2, cfg)?                  // reads the cut; writes nothing
//!   rsvd  = RsvdPage::new(bd, buf, chip.tx_pkt_desc_sz)?
//!   fw    = request_firmware(chip.fw_name)               // the caller's bytes
//!   info  = ctrl.probe(hal, &[rsvd.plan(), ..], &mut rsvd, fw, phy_map, log_map).await?   // e-fuse, MAC, features
//!   ctrl.init_pci(hal, &pci).await?
//!
//! open:
//!   h2cq = TxRing::new(bar2', TxQueue::H2c, ..)?;  beq = TxRing::new(.., TxQueue::Be, ..)?;  rxq = RxRing::new(..)?
//!   ctrl.bring_up(hal, &[rsvd_plan, h2cq.plan(), beq.plan(), rxq.plan()], &mut rsvd, &mut h2cq, fw).await?
//!   irq = ctrl.irq_handle()
//!
//! interrupt (no hal, no driver state):
//!   ev = irq.take_irq()                                  // masks, reads, acks
//!   if ev.gone { the device left }
//!   ev.tx_done(q) → q.reclaim(), ev.rx() → RX owner, ev.c2h_cmd() → ctrl.on_c2h_cmd(hal)
//!   afterwards: irq.enable(rx_still_polling)
//!
//! transmit:   slot = beq.transmit(&desc, frame)?; beq.kick(hal)
//! receive:    rxq.poll(hal, budget)?; while let RxNext::Buf(b) = rxq.next_buf() { copy out; rxq.release(&b) }; rxq.publish(hal)
//! command:    ctrl.h2c_command(hal, &cmd).await?;  ctrl.submit_h2c_packet(hal, &mut h2cq, sub, payload)?
//! crash:      if ctrl.on_c2h_cmd(hal)? == Escalation::Restart { ctrl.stop(hal).await; rings.reset(); bring_up again }
//! close:      ctrl.stop(hal).await?; rings.reset()
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "rtw88";

#[cfg(test)]
extern crate std;

pub mod chip;
pub mod ctrl;
pub mod error;
pub mod fifo;
pub mod fwdl;
pub mod irq;
mod mac;
pub mod pcie;
pub mod power;
pub mod queue;
pub mod quirks;
pub mod regs;
pub mod rsvd;
pub mod rx;
pub mod seq;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use chip::{ChipId, ChipInfo, Wcpu};
pub use ctrl::{Config, Controller, Escalation, Recovery, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Irq, IrqHandle};
pub use queue::TxQueue;
pub use rsvd::RsvdPage;
pub use rx::{RxBuf, RxNext, RxRing};
pub use tx::{RingId, RingPlan, TxRing};
