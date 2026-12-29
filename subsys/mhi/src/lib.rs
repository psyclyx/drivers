//! # halos-mhi
//!
//! A pure, verified, `no_std` host side of the Qualcomm Modem Host
//! Interface (MHI) bus: the core of Linux `drivers/bus/mhi/host` without
//! the kernel. MHI is how a host talks to Qualcomm modems and WLAN chips
//! over PCIe (ath11k, ath12k, `mhi_pci_generic` modems): firmware goes
//! down over BHI/BHIe, the device runs an MHI state machine (RESET,
//! READY, M0..M3, SYS_ERR) and execution environments (PBL, SBL, AMSS,
//! RDDM), and data moves over channels — transfer rings the host fills,
//! completed through event rings the device fills — set up through a
//! command ring and context arrays in host memory.
//!
//! A controller driver (ath11k's `mhi.c`) supplies its register region,
//! its channel and event tables ([`config`]) and the firmware; clients
//! (QRTR over the "IPCR" channels, a modem's QMI/MBIM/IP channels) use
//! channels.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | `MHI`, `BHI`, `BHIE` register maps with Linux's names |
//! | [`wire`] | ring elements (commands, TREs, events), context structures, BHIe vector entries, the MHI state / EE / code enumerations; pure, usable alone |
//! | [`ring`] | address-based ring arithmetic (`struct mhi_ring`), pure, Kani-proved |
//! | [`pm`] | the PM state table (`mhi_tryset_pm_state()`) and the wake vote, pure, Kani-proved |
//! | [`config`] | channel/event/controller tables, the firmware load type |
//! | [`image`] | the image as segments, the FBC split, the vector table |
//! | [`host`] | [`Host`]: prepare, power up, events, commands, channels, wake, interrupts, recovery, RDDM, power down; [`Timeouts`], [`Config`] |
//! | [`chan`] | [`Channel`]: one transfer ring, owned by its client |
//! | [`error`] | the error vocabulary |
//!
//! ## Who owns what
//!
//! * the controller driver owns a [`Host<M, D, E>`](Host): the register
//!   region `M`, the context buffer, the command ring and `E` event rings
//!   (each a `D: DmaBuffer` it allocated), the PM state, the wake vote;
//! * each client owns its [`Channel<D2>`](Channel) values: the transfer
//!   ring memory and its pointers. The host writes the channel's context
//!   and doorbell, so queueing and completing go through the host;
//! * the firmware image is the caller's memory: [`Image`] names it as
//!   `Segment`s plus a buffer for the BHIe vector table;
//! * an [`IrqHandle`] (`Clone`) reads `MHISTATUS`/`BHI_EXECENV` for an
//!   interrupt context.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Linux guards the PM state with
//! `pm_lock`, rings with per-ring spinlocks and transitions with
//! `pm_mutex` plus a workqueue; here every mutation takes `&mut Host`,
//! and the caller decides who holds it. The IRQ context only reads
//! ([`IrqHandle::take_irq`]); the owner applies the result with
//! [`Host::on_irq`] and drains events with [`Host::poll_ctrl`] /
//! [`Host::poll_data`].
//!
//! ## Waiting
//!
//! Sync primitives that never wait: [`Host::send_cmd`],
//! [`Host::poll_ctrl`], [`Host::poll_data`], [`Host::queue`],
//! [`Host::complete`], [`Host::ring_channel`], [`Host::wake_get`]/
//! [`wake_put`](Host::wake_put), [`Host::rddm_prepare`]. The `async fn`s
//! ([`power_up`](Host::power_up), [`start_channel`](Host::start_channel),
//! [`stop_channel`](Host::stop_channel), [`reset_channel`](Host::reset_channel),
//! [`recover`](Host::recover), [`rddm_download`](Host::rddm_download),
//! [`force_rddm`](Host::force_rddm), [`power_down`](Host::power_down))
//! poll registers and event rings under labelled [`Timeouts`] bounds;
//! what Linux's `st_worker` does on a workqueue happens inside them.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Host::new`] (no I/O; validates the tables and buffers) | `mhi_register_controller()` |
//! | handoff | [`Host::prepare`]: BHI/BHIe located, contexts written | `mhi_prepare_for_power_up()` |
//! | reset | [`Host::power_up`]: BHI vector, SYS_ERR clear, firmware load, READY | `mhi_async_power_up()`, `mhi_fw_load_handler()`, `mhi_ready_state_transition()` |
//! | configure | `init_mmio` and M0 inside `power_up`; [`Host::start_channel`] | `mhi_init_mmio()`, `mhi_prepare_for_transfer()` |
//! | start | [`State::Mission`]: queue, complete | `mhi_pm_mission_mode_transition()` |
//! | stop | [`Host::power_down`] | `mhi_power_down()` |
//! | recover | the [`Escalation`] of an error or interrupt: [`Host::recover`], [`Host::rddm_download`] then a power cycle, or a power cycle | `mhi_pm_sys_error_transition()`, `MHI_CB_EE_RDDM`, `MHI_CB_FATAL_ERROR` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! controller probe (e.g. ath11k_mhi_register + ath11k_mhi_start):
//!   cfg = Config { fw_load: FwLoad::Fbc, sbl_size: 512K, seg_len: 512K, rddm: true,
//!                  ..Config::new(&QCA6390, bar_len) }
//!   host = Host::new(bar0, ctx_buf, cmd_buf, [er0_buf, er1_buf], cfg)?
//!   host.prepare(hal)?
//!   split = mhi::image::fbc_split(fw, sbl_size)            // copy into DMA segments
//!   host.power_up(hal, &mut Image { sbl: Some(sbl), amss: Some(Bhie { segments, vector }) }).await?
//! a client (QRTR on 20/21):
//!   ul = Channel::new(ul_buf, &QCA6390.channels[0])?; host.start_channel(hal, &mut ul).await?
//!   dl = Channel::new(dl_buf, &QCA6390.channels[1])?; host.start_channel(hal, &mut dl).await?
//!   for b in rx_bufs { host.queue(hal, &mut dl, b, TreFlags::EOT)? }
//!   host.queue(hal, &mut ul, packet, TreFlags::EOT)?
//! interrupt / poll loop:
//!   esc = host.on_irq(irq.take_irq())
//!   while let Some(t) = host.poll_data(hal, 1)? { host.complete(hal, chan_for(t.chan), &t, |x| ..)? }
//!   while let Some(ev) = host.poll_ctrl(hal)? { .. }
//! errors:
//!   match host.escalation(&e) { Escalation::Recover => host.recover(hal, &mut image).await?, .. }
//! ```
//!
//! ## Not implemented
//!
//! Suspend/resume (M3 entry and exit: `mhi_pm_suspend()`/`resume()`),
//! offload channels, client-managed and hardware-accelerated event rings
//! beyond filling them, RSC (coalesced) channels, bounce buffers, the
//! time-sync and bandwidth-scaling responses, EDL image selection, the
//! panic-time RDDM path, `mhi_pci_generic`'s device table. See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "mhi";

#[cfg(test)]
extern crate std;

pub mod chan;
pub mod config;
pub mod error;
pub mod host;
pub mod image;
pub mod pm;
pub mod regs;
pub mod ring;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use chan::{Channel, ChannelState, Xfer};
pub use config::{ChannelConfig, ControllerConfig, DbMode, Dir, ErType, EventConfig, FwLoad};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use host::{
    BhiError, Config, CtrlEvent, CtxLayout, Detected, Escalation, Host, Irq, IrqHandle, RddmStatus,
    State, Timeouts, escalation,
};
pub use image::{Bhie, Image, NoVector};
pub use pm::{PmState, Wake};
pub use ring::MhiRing;
pub use wire::{Command, Ee, EvCode, MhiState, Transfer, TreFlags};
