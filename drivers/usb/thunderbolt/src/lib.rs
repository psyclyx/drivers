//! # halos-thunderbolt
//!
//! A pure, verified, `no_std` Thunderbolt / USB4 host: the hardware
//! knowledge of Linux `drivers/thunderbolt` without the kernel. The Native
//! Host Interface (NHI) and its DMA rings (`nhi.c`, `nhi_regs.h`, `pci.c`),
//! the control channel to routers (`ctl.c`, `tb_msgs.h`), router and
//! adapter configuration space and the USB4 router operations (`switch.c`,
//! `usb4.c`, `cap.c`, `tb_regs.h`), Thunderbolt 1-3 link controllers and
//! the time management unit (`lc.c`, `tmu.c`), paths and PCIe, USB3 and
//! DisplayPort tunnels (`path.c`, `tunnel.c`), and the software connection
//! manager that enumerates routers, bonds their links, pairs DisplayPort
//! resources, accounts link bandwidth and reacts to hot plug (`tb.c`). No
//! workqueues, no device model, no `dma_pool`, no locks.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the NHI register map (`hw::regs!` map [`regs::NHI`]) with Linux's names; the ICL vendor-specific configuration registers |
//! | [`wire`] | pure codecs, usable alone: CRC-32C, route strings, control packets and answer matching, the ring descriptor, router/adapter/path configuration layouts, USB4 router operations and the credit and bandwidth arithmetic |
//! | [`ring`] | [`ring::Ring`]: one hop's TX or RX descriptor ring over a `DmaBuffer` (the data path); the interrupt and vector index math |
//! | [`ctrl`] | [`Config`]/[`Timeouts`]/[`Retries`], [`Controller`]: the NHI lifecycle, ring programming, interrupts, the firmware mailbox; [`IrqHandle`] |
//! | [`ctl`] | [`Ctl`]: the control channel: sync submit/poll, `async` reads and writes with Linux's retries, the event queue |
//! | [`topology`] | routers and adapters as data, the path walk, HopID allocation |
//! | [`path`] | paths: allocation (with the lane of a dual link), activation with NFC credits, deactivation |
//! | [`lc`] | Thunderbolt 2/3 link controllers: port configured, reset, sleep and wake, bonding attribute, DP sinks, the internal xHCI |
//! | [`tmu`] | the time management unit: modes, init, enable, disable, the post-time handshake |
//! | [`dp`] | DisplayPort adapters: enables, HopIDs, HPD, capabilities, the CM handshake, bandwidth allocation mode registers |
//! | [`tunnel`] | PCIe, USB3 and DisplayPort tunnels |
//! | [`cm`] | [`Domain`]: the software connection manager (links, TMU, DP resources and bandwidth in submodules) |
//! | [`quirks`] | `nhi_ids[]` and the host-interface quirks |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over the NHI's BAR0,
//! [`DmaBuffer`](hw::DmaBuffer) over memory the NHI can reach, and the
//! `hw` effect traits for waiting and ordering. Every mutable piece of
//! state is a value the caller owns:
//!
//! * one [`Controller<M>`](Controller): the register handle, the
//!   configuration, the interrupt-enable shadow and which hops have rings.
//! * one [`Ctl<M, D>`](Ctl): the hop-0 rings, the control frames, the
//!   pending request and the event queue.
//! * one [`Domain<R, P, T>`](Domain): the routers (up to `R`, each with up
//!   to `P` adapters), up to `T` tunnels, the connection manager's state.
//!   Its operations borrow the `Ctl` for their duration.
//! * any number of data [`ring::Ring`]s (a networking or DMA-test
//!   client's), each owning its descriptor memory; payload is the
//!   caller's, passed as `hw::Segment`s.
//! * an [`IrqHandle<M>`](IrqHandle) (`Clone`) for interrupt context.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. The `Controller`, `Ctl` and
//! `Domain` belong to one control context; the connection manager is
//! single-threaded in Linux too (`tb->lock`). A data ring is used from one
//! context at a time; different rings share nothing but the NHI-wide
//! registers their start and stop touch, which go through the
//! `Controller`. The IRQ context only reads (and, without auto-clear,
//! acknowledges) the notify registers ([`IrqHandle::take_irq`]); the
//! owners of the rings it names poll them.
//!
//! Memory ordering is the driver's: every descriptor publish issues the
//! [`Fence::DmaWrite`](hw::Fence) Linux's `iowrite32()` implies, every
//! completion read the `Fence::DmaRead` after the ownership check, with
//! `sync_for_*` around every descriptor and frame access.
//!
//! ## Waiting
//!
//! Ring methods and the channel's [`submit`](Ctl::submit)/[`poll`](Ctl::poll)
//! never wait and never log. Everything else is `async fn` yielding only
//! through `Sleep::sleep` inside a labelled wait bounded by
//! [`Timeouts`] (Linux's values in [`Timeouts::LINUX`]): a control-channel
//! answer (100 ms per attempt, four attempts), a router status bit, a
//! router operation, a lane adapter's link, a path entry draining, the
//! USB3 CM handshake, a PCIe LTSSM. While waiting, the channel reads
//! `REG_CAPS` every [`Timeouts::fatal_check`], so a vanished NHI is
//! `Gone` rather than a timeout.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Config::for_pci`], [`Controller::new`] (reads `REG_CAPS`), [`Ctl::new`], [`Domain::new`] | `nhi_pci_probe()`, `nhi_probe()` up to the first write |
//! | handoff | [`Controller::init_pci`] (ICL: force power, firmware ready, LTR); [`Controller::require_software_cm`] | `icl_nhi_resume()`, `nhi_select_cm()` |
//! | reset | [`Controller::reset`] (host router reset on v2, interrupts off); in [`Domain::start`] the host router's adapters are reset on USB4 v1 | `nhi_reset()`, `nhi_disable_interrupts()`, `tb_switch_reset()` |
//! | configure | [`Ctl::start`]; [`Domain::start`] (host router configured and added) | `tb_ctl_start()`, `tb_start()` |
//! | start | [`Domain::process`] on every event: routers enumerated (links bonded and configured, TMU on), USB3 tunnels, DP tunnels when a monitor appears, DPRX reads and DPTX bandwidth requests; [`Domain::authorize`]: PCIe tunnels; [`Domain::tunnel_dp`]: DP tunnels on request | `tb_handle_hotplug()`, `tb_scan_port()`, `tb_configure_link()`, `tb_enable_tmu()`, `tb_tunnel_usb3()`, `tb_tunnel_dp()`, `tb_handle_dp_bandwidth_request()`, `tb_tunnel_pci()` |
//! | stop | [`Domain::suspend`] (routers to sleep); [`Domain::stop`], [`Ctl::stop`], [`Controller::shutdown`], [`Controller::fini_pci`] | `tb_suspend_noirq()`, `tb_stop()`, `tb_ctl_stop()`, `nhi_shutdown()` |
//! | recover | an unplug tears down every tunnel through the router that left; lost events rescan the domain; a vanished NHI is `Gone` and the caller starts over | `tb_free_invalid_tunnels()`, `tb_switch_remove()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (PCI function in nhi_ids[]):
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?          // None: not an NHI
//!   nhi  = Controller::new(bar0, cfg)?                        // REG_CAPS
//!   nhi.init_pci(hal, &pci).await?                            // ICL: power, FW ready, LTR
//!   nhi.require_software_cm()?                                // firmware CM mode: not here
//!   nhi.reset(hal).await?                                     // HRR (v2), interrupts off
//!   ctl  = Ctl::new(nhi.mmio_handle(), tx_desc, rx_desc, frames, &cfg)?
//!   ctl.start(hal, &mut nhi)?                                 // hop-0 rings, RX buffers posted
//!   dom  = Domain::<8, 16, 8>::new(&cfg)
//!   dom.start(hal, &mut ctl, cfg.host_reset).await?           // host router; reset its ports
//!
//! interrupt (MSI): irq = handle.take_irq(); if irq.has(0, Dir::Rx) { wake the CM }
//! CM loop (on a wakeup, or a timer):
//!   changes = dom.process(hal, &mut ctl).await?               // plug/unplug, DP, rescans
//!   if changes.dp_pending > 0 { call process again after cfg.timeouts.dprx_poll }
//!   for each new router the user approves: dom.authorize(hal, &mut ctl, id).await?
//!   dom.tunnel_dp(hal, &mut ctl).await?                       // optional: pair DP resources now
//! system sleep:
//!   dom.suspend(hal, &mut ctl).await?                         // DP down, routers asleep
//! remove:
//!   dom.stop(hal, &mut ctl, cfg.host_reset).await?; ctl.stop(&mut nhi)?; nhi.shutdown(hal); nhi.fini_pci(&pci)
//!   (tx_desc, rx_desc, frames) = ctl.into_buffers()
//! ```
//!
//! ## Not implemented
//!
//! The firmware connection manager (`icm.c`), DMA tunnels, XDomain
//! (host-to-host), asymmetric links and CLx, retimers, NVM upgrade and
//! DROM parsing, resume from sleep, runtime PM. See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "thunderbolt";

#[cfg(test)]
extern crate std;

pub mod cm;
pub mod ctl;
pub mod ctrl;
pub mod dp;
pub mod error;
pub mod lc;
pub mod path;
pub mod quirks;
pub mod regs;
pub mod ring;
pub mod tmu;
pub mod topology;
pub mod tunnel;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use cm::{Changes, Domain};
pub use ctl::{Ctl, Event, Hotplug, Inbound, Notification, Sent};
pub use ctrl::{
    Config, Controller, Detected, Irq, IrqHandle, Retries, RingOptions, State, Timeouts,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use quirks::{Board, Ops, Quirks};
pub use ring::{Dir, Ring};
pub use topology::{PortRef, RouterId};
pub use tunnel::Tunnel;
pub use wire::Route;
