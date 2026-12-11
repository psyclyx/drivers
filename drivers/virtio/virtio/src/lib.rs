//! # pure-virtio
//!
//! A pure, verified, `no_std` virtio stack: the PCI transport (modern and
//! legacy) and the virtio-mmio transport (versions 1 to 3), split and
//! packed virtqueues, and the virtio-net, virtio-blk, virtio-scsi,
//! virtio-console, virtio-rng, virtio-input, virtio-gpu (2D) and
//! virtio-balloon device types. It is the hardware knowledge of Linux
//! `drivers/virtio/` (`virtio.c`, `virtio_ring.c`, `virtio_pci_common.c`,
//! `virtio_pci_modern.c`, `virtio_pci_modern_dev.c`, `virtio_pci_legacy.c`,
//! `virtio_pci_legacy_dev.c`, `virtio_mmio.c`, `virtio_input.c`,
//! `virtio_balloon.c`), `drivers/net/virtio_net.c`,
//! `drivers/block/virtio_blk.c`, `drivers/scsi/virtio_scsi.c`,
//! `drivers/char/virtio_console.c`, `drivers/char/hw_random/virtio-rng.c`
//! and `drivers/gpu/drm/virtio/`, plus the VIRTIO 1.2 specification, without
//! the kernel: register layouts, the status handshake, feature policy,
//! ring index arithmetic and event suppression, header formats and every
//! decision are taken from Linux and cited where used; nothing of its
//! structure (`struct virtio_device`, the virtio bus, `vring_virtqueue`'s
//! `kmalloc`ed state, napi, blk-mq, the SCSI midlayer, DRM) is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`pci`] | `Transport` trait; [`pci::modern::Modern`] (capability-located structures, `Reg`/`bitfield!` common config) and [`pci::legacy::Legacy`] (I/O block); [`pci::cap`] walks the vendor capabilities over a caller [`PciConfig`] |
//! | [`mmio`] | [`MmioTransport`]: the virtio-mmio register block (version 1 PFN queues, version 2/3 64-bit addresses), [`MmioInfo`] identification |
//! | [`ring`] | `Virtqueue` trait and [`ring::exec_on`] (kick, wait for a token's used entry); [`ring::split::SplitQueue`] and [`ring::packed::PackedQueue`] with indirect tables and `EVENT_IDX`; [`ring::wire`] descriptor codecs; [`ring::layout`] |
//! | [`net`] | virtio-net: header, feature policy, mergeable reassembly, tx chain, control queue, config space |
//! | [`blk`] | virtio-blk: request header/status, limits, request chains for every request type |
//! | [`scsi`] | virtio-scsi: request/response headers, LUN addressing, TMF and AN on the control queue, events; CDBs are the caller's bytes (the `pure-scsi` crate builds them) |
//! | [`console`] | virtio-console: multiport control messages, port queues, console size, emergency write |
//! | [`rng`] | virtio-rng: the entropy request and `copy_data()`'s clamp |
//! | [`input`] | virtio-input: configuration-space queries (name, ids, bitmaps, `absinfo`), event and status queues |
//! | [`gpu`] | virtio-gpu 2D: the control-queue command channel, fences, cursor queue, display info; `fb::Format` ↔ `VIRTIO_GPU_FORMAT_*`, EDID through `fb::Edid`, damage through `fb::rect` |
//! | [`balloon`] | virtio-balloon: inflate/deflate PFN arrays, target and `actual`, the statistics queue |
//! | [`ctrl`] | `Controller`, `Config`, `Timeouts`, `State`: the async control path over any `Transport` |
//! | [`features`] | the 64-bit feature set and the transport negotiation policy |
//! | [`quirks`] | the PCI id arithmetic and the (platform-policy) quirk set |
//! | [`error`] | `hw::Error` over this crate's vocabulary (`Wait`, `Invalid`, `Unsupported`, `Fault`) |
//!
//! The eight device classes are cargo features (`net`, `blk`, `scsi`,
//! `console`, `rng`, `input`, `gpu`, `balloon`; all on by default). Without
//! one, its module holds only its `wire` codecs; the transports, rings and
//! control path are always built. `gpu` pulls in `pure-fb`.
//!
//! ## Who owns what
//!
//! The caller implements the `pure-hw` traits: [`PciConfig`]
//! for the function's configuration space (used once, to find the
//! structures), [`Mmio`](hw::Mmio) for each located register window,
//! [`DmaBuffer`](hw::DmaBuffer) for ring memory, and [`Hal`](hw::Hal)
//! for time, sleeping and fences. Every mutable piece of driver state is a
//! value the caller owns:
//!
//! * one [`Controller<X>`](ctrl::Controller) per device: the transport
//!   windows and the lifecycle state. Driven by one task.
//! * one [`Virtqueue`] value per queue
//!   ([`SplitQueue`](ring::split::SplitQueue) or
//!   [`PackedQueue`](ring::packed::PackedQueue)): owns the ring memory,
//!   the per-descriptor token table (a const-generic array) and the notify
//!   register handle. The unit of exclusive access on the data path: in a
//!   kernel, one per CPU or per blk-mq hardware context, under whatever
//!   exclusion the caller has.
//! * the device-type state ([`net::NetDevice`], [`blk::BlkDevice`],
//!   [`scsi::ScsiDevice`], [`console::ConsoleDevice`], [`input::InputDevice`],
//!   [`gpu::GpuDevice`] with its [`gpu::Fences`], [`balloon::BalloonDevice`]): pure
//!   values derived from the features and the configuration space.
//! * all payload and all buffers: posted as [`hw::Segment`]s with a
//!   caller token, returned as `(token, len)`. The virtio-net header and
//!   the virtio-blk request header live in caller memory too; the crate
//!   encodes them ([`net::wire::NetHdr`], [`blk::wire::OutHdr`]) and the
//!   caller writes them.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. The caller may use each virtqueue from one
//! context at a time (the submitting CPU plus the completion handler, with
//! its own exclusion), different virtqueues concurrently (they share no
//! state and each has its own notify location), and the controller from
//! one task. Memory ordering is the driver's: every `virtio_wmb()`,
//! `virtio_rmb()`, `virtio_mb()` and `virtio_store_mb()` of
//! `virtio_ring.c` is a [`Fence`](hw::Fence) the queue issues
//! (`Full` for all of them under `VIRTIO_F_ORDER_PLATFORM`), with
//! `DmaBuffer::sync_for_*` around every ring access.
//!
//! ## Waiting
//!
//! Data-path methods ([`add`](ring::Virtqueue::add), [`kick`](ring::Virtqueue::kick),
//! [`poll_used`](ring::Virtqueue::poll_used), the callback controls) never
//! wait, format or take a `Duration`. Control-path methods are `async fn`
//! and yield only through [`Sleep::sleep`](hw::Sleep::sleep); every bound
//! is in [`ctrl::Timeouts`] ([`Timeouts::LINUX`](ctrl::Timeouts::LINUX)),
//! carried in [`Config::timeouts`](ctrl::Config::timeouts). Linux bounds
//! none of virtio's waits; the bounds here are documented as this crate's.
//!
//! ## Lifecycle
//!
//! The stages every driver in this workspace shares, in virtio's words:
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`pci::cap::discover`], [`Modern::map`](pci::modern::Modern::map) / [`Legacy::new`](pci::legacy::Legacy::new) / [`MmioTransport::attach`], [`Controller::new`](ctrl::Controller::new) (reads features and `num_queues`; writes nothing) | `virtio_pci_probe()`, `vp_modern_probe()` / `vp_legacy_probe()` / `virtio_mmio_probe()` |
//! | handoff | none (no firmware owns a virtio device) | |
//! | reset | [`Controller::reset`](ctrl::Controller::reset): status 0, wait for 0, `ACKNOWLEDGE` | `virtio_reset_device()`, `register_virtio_device()` |
//! | configure | [`negotiate`](ctrl::Controller::negotiate) → [`net::validate`] / [`refine_features`](ctrl::Controller::refine_features) → [`features_ok`](ctrl::Controller::features_ok); [`setup_queue`](ctrl::Controller::setup_queue), [`set_queue_vector`](ctrl::Controller::set_queue_vector), [`set_config_vector`](ctrl::Controller::set_config_vector), [`enable_queue`](ctrl::Controller::enable_queue) | `virtio_dev_probe()`, `virtio_features_ok()`, `vp_find_vqs()`, `vp_modern_find_vqs()` |
//! | start | [`driver_ok`](ctrl::Controller::driver_ok) | `virtio_device_ready()` |
//! | stop | [`reset`](ctrl::Controller::reset) again (virtio has no quiesce short of reset); per queue, [`reset_queue`](ctrl::Controller::reset_queue) with `VIRTIO_F_RING_RESET` | `virtio_reset_device()`, `vp_modern_disable_vq_and_reset()` |
//! | recover | [`on_irq`](ctrl::Controller::on_irq) (a configuration interrupt with `DEVICE_NEEDS_RESET` is `Fault::NeedsReset`) / [`Virtqueue::fault`] → `reset`, negotiate, set up again | `virtio_break_device()` + a driver reset |
//!
//! The interrupt path is its own value: [`Controller::irq_handle`](ctrl::Controller::irq_handle)
//! gives an [`IrqHandle`] whose [`take_irq`](IrqHandle::take_irq) reads and
//! acknowledges the ISR with no `hal`, and the owner applies the [`Irq`]
//! (queues: `on_interrupt`; controller: `on_irq`; device class:
//! `config_changed`). Each virtqueue's indices are a `Copy` snapshot
//! (`state()`/`from_parts`) and its memory comes back with `into_buffers`.
//!
//! ## Wiring it into a kernel
//!
//! What Linux `virtio_pci_probe()` + `virtnet_probe()`/`virtblk_probe()`
//! do, as the caller's sequence:
//!
//! ```text
//! probe:
//!   cfg    = Config::for_pci(PciKey::read_from(&pci_config))?  // id arithmetic, Timeouts::LINUX
//!   layout = cap::discover(&pci_config)?                     // None -> legacy BAR0
//!   xport  = Modern::map(&layout, |cap| map BAR cap.bar at cap.offset for cap.length)?
//!   ctrl   = Controller::new(xport, cfg)?                     // reads only
//!   ctrl.reset(hal).await?                                    // status 0, wait, ACKNOWLEDGE
//!   ctrl.negotiate(hal, net::wanted(ctrl.kind()))?;  net::validate(&mut ctrl)?;  ctrl.features_ok(hal)?
//!   dev    = NetDevice::identify(&ctrl)?                      // hdr_len, rx mode, pairs, MAC, MTU
//!   for each queue i: vq = SplitQueue::new(size, ring_mem, align, ctrl.notifier(i)?, QueueOptions::from_features(ctrl.features()))?
//!                     ctrl.setup_queue(hal, i, size, &vq.addrs())?;  ctrl.set_queue_vector(i, Some(v))?
//!   ctrl.set_config_vector(Some(0))?;  for each i: ctrl.enable_queue(i);  ctrl.driver_ok(hal)?
//!   irq    = ctrl.irq_handle()                                // for the INTx handler
//!
//! data path (owner of a queue):
//!   vq.add(hal, &out_segments, &in_segments, token)?;  vq.kick(hal);
//!   while let Some(Used { token, len, .. }) = vq.poll_used(hal) { .. }
//!   interrupt: if vq.on_interrupt() { drain; while !vq.enable_callbacks(hal) { drain } }
//!
//! virtio-net rx: post in-buffers of dev.rx_buf_len(ring); feed used entries to
//!   net::rx::Reassembler::used(token, len, || NetHdr::decode(&DmaBytes(&buf), hdr_len))
//! virtio-net tx: write tx_header(offload).encode() into a header buffer; net::tx::transmit(vq, hal, hdr_seg, payload, token)
//! virtio-net ctrl: net::ctrl::exec(hal, &mut cvq, &mut cmd_buf, &Command::new(class, cmd, payload), token, ctrl.timeouts()).await
//! virtio-blk: blk::submit(vq, hal, &Request::Out { sector }, 0, &area, &mut hdr_buf, &data, token, &mut scratch)?; vq.kick(hal)
//!
//! interrupt (INTx): let i = irq.take_irq();  ctrl.on_irq(hal, i)?;  i.queue() -> each vq.on_interrupt()
//! config change (i.config() or the config vector):
//!   ev = dev.config_changed(&ctrl)?;  if ev.announce { ARP; net::ctrl::announce_ack() }
//! recovery: on Fault::NeedsReset or vq.fault(): ctrl.reset(hal).await, negotiate.., vq.reset(), setup again
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "virtio";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod features;
pub mod mmio;
pub mod pci;
pub mod quirks;
pub mod ring;

// Each device class is a cargo feature; its `wire` codecs are built
// without it (a trace reader or fuzzer wants them alone, and the error
// vocabulary names their status types).
#[cfg(feature = "balloon")]
pub mod balloon;
/// virtio-balloon's wire formats (the `balloon` feature adds the driver).
#[cfg(not(feature = "balloon"))]
pub mod balloon {
    pub mod wire;
}
#[cfg(feature = "blk")]
pub mod blk;
/// virtio-blk's wire formats (the `blk` feature adds the driver).
#[cfg(not(feature = "blk"))]
pub mod blk {
    pub mod wire;
}
#[cfg(feature = "console")]
pub mod console;
/// virtio-console's wire formats (the `console` feature adds the driver).
#[cfg(not(feature = "console"))]
pub mod console {
    pub mod wire;
}
#[cfg(feature = "gpu")]
pub mod gpu;
/// virtio-gpu's wire formats (the `gpu` feature adds the driver).
#[cfg(not(feature = "gpu"))]
pub mod gpu {
    pub mod wire;
}
#[cfg(feature = "input")]
pub mod input;
/// virtio-input's wire formats (the `input` feature adds the driver).
#[cfg(not(feature = "input"))]
pub mod input {
    pub mod wire;
}
#[cfg(feature = "net")]
pub mod net;
/// virtio-net's wire formats (the `net` feature adds the driver).
#[cfg(not(feature = "net"))]
pub mod net {
    pub mod wire;
}
#[cfg(feature = "rng")]
pub mod rng;
#[cfg(feature = "scsi")]
pub mod scsi;
/// virtio-scsi's wire formats (the `scsi` feature adds the driver).
#[cfg(not(feature = "scsi"))]
pub mod scsi {
    pub mod wire;
}

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, State, Timeouts};
pub use error::{Error, Result};
pub use features::Features;
pub use hw::{PciConfig, PciId, PciKey, Segment};
pub use mmio::{MmioInfo, MmioTransport};
pub use pci::{DeviceStatus, Irq, IrqHandle, Isr, Kind, Transport};
pub use quirks::{DeviceType, Quirks, VirtioIdentity};
pub use ring::{
    AddError, BadRing, NotifyMode, NotifyReg, QueueAddrs, QueueOptions, Slot, Used, Virtqueue,
};
