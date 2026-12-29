//! # halos-usb
//!
//! A pure, `no_std`, allocation-free reimplementation of the Linux USB
//! core (`drivers/usb/core`: `hub.c`, `message.c`, `config.c`,
//! `quirks.c`, `generic.c`) and of the class drivers a machine needs to
//! boot from and type on a USB device: HID boot keyboards and mice
//! (`drivers/hid/usbhid/usbkbd.c`, `usbmouse.c`) and mass storage over
//! the Bulk-Only Transport (`drivers/usb/storage/transport.c`).
//!
//! The core sits on a [`HostController`], the
//! boundary Linux calls `struct hc_driver` plus URBs. `halos-xhci`'s
//! `hcd::XhciHost` (its feature `usb`) implements it; a test uses the
//! software host in `halos-usb-model`. The bundled class drivers are
//! features: `storage` (Bulk-Only) and `hid` (boot HID), both default. Streams and isochronous
//! transfers are additive trait methods (`alloc_streams`, `submit_stream`,
//! `submit_isoch`) for the class crates beside this one: `halos-usb-uas`,
//! `halos-usb-ncm`, `halos-usb-audio`. SCSI commands for mass storage come
//! from `halos-scsi` (`scsi`), which callers depend on directly.
//!
//! ## Layers
//!
//! | Module    | Contents |
//! |-----------|----------|
//! | [`wire`]  | Chapter 9 SETUP packet and descriptors, BOS, strings, the hub class (chapter 11), the HID descriptor and boot reports, the Bulk-Only CBW/CSW. Pure encode/decode, usable alone. |
//! | [`config`]| `usb_parse_configuration` and friends: Linux's tolerant configuration parser as an iterator of items and notices, and a fixed-capacity collector. |
//! | [`quirks`]| `usb_quirk_list[]`, the interface and AMD lists, `usb_endpoint_ignore[]`, the hub id table, as `const` data and `hw::flags!` sets. |
//! | [`lpm`]   | USB 2 / USB 3 link power management decisions (MEL/PEL/SEL arithmetic, SET_SEL payload). |
//! | [`host`]  | The [`HostController`] trait, topology, transfer requests and completions, `usb_bulk_msg`. |
//! | [`hub`]   | The hub driver for the root hub and external hubs: port status, debounce, reset (warm and hot), power, over-current, the `port_event`/`hub_event` decisions. |
//! | [`port`]  | `hub_port_connect` as a synchronous machine ([`PortMachine`]): debounce deadlines and enumeration attempts as actions the caller performs. |
//! | [`enumerate`] | `hub_port_connect`/`hub_port_init` (both enumeration schemes, retries, ep0 fix-up, BOS, LPM), descriptor reads, `usb_choose_configuration`, SET_CONFIGURATION / SET_INTERFACE, CLEAR_HALT, strings, disconnect. |
//! | [`class`] | HID boot keyboard/mouse and the Bulk-Only mass-storage transport. |
//! | [`ctrl`]  | [`Config`]: every bound, delay and retry count with Linux's values, and the enumeration policy switches. |
//! | [`error`] | [`Error`] with what was being waited for. |
//!
//! ## Who owns what
//!
//! The caller owns everything and hands it in by reference; nothing here
//! is global and nothing allocates.
//!
//! * The host controller value (`HC: HostController`): slots, rings and
//!   the event source. Every core function takes `&mut HC`.
//! * One [`Hub`] per hub (the root hub from
//!   [`Hub::root`](hub::Hub::root), external hubs from
//!   [`Hub::configure`](hub::Hub::configure)): its descriptor, power
//!   budget, TT and the per-port bit sets (`attached`, `removed_bits`,
//!   `warm_reset_bits`). A hub's port operations take `&mut self`.
//! * One [`Device`] per enumerated device: address,
//!   speed, topology, descriptor, quirks, LPM state. `Copy`, plain data.
//! * A scratch [`DmaBuffer`](hw::DmaBuffer) for control data stages
//!   (descriptors, status words): the core writes SETUPs' data there and
//!   reads results back through [`DmaBytes`](hw::DmaBytes).
//! * Per class binding: a [`BulkOnly`] (tag,
//!   learnt CSW signature, flags) with its 32-byte `iobuf`, a
//!   [`Keyboard`] (the previous report) and the
//!   report buffer its interrupt transfer lands in.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Linux serialises a hub's
//! ports with the hub's device lock and runs `hub_event` on a workqueue;
//! here the event loop is the caller's: it owns the `Hub`s and the host,
//! and calls [`Hub::port_event`](hub::Hub::port_event) /
//! [`enumerate::port_connect`] from one task. Class data paths
//! ([`BootInterface::submit`],
//! [`HostController::take_completion`])
//! are synchronous and may run wherever the caller keeps the host.
//!
//! ## Waiting
//!
//! Data-path functions never wait. Control-path functions are `async fn`
//! whose only `Pending` comes from [`Sleep::sleep`](hw::Sleep::sleep)
//! (directly or inside the host's bounded waits). Every bound and fixed
//! delay is a field of [`Timeouts`] in
//! [`Config::timeouts`](ctrl::Config::timeouts), with Linux's value in
//! [`Timeouts::LINUX`](ctrl::Timeouts::LINUX); a transfer the caller waits
//! for is polled every `event_poll`.
//!
//! ## Lifecycle
//!
//! The stages every driver in this workspace shares, for a USB bus:
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Hub::root`](hub::Hub::root) (reads the root port count; touches nothing) | `usb_add_hcd()` → `register_root_hub()` |
//! | handoff | the host controller's (`xhci::Controller::bios_handoff`) | `quirk_usb_handoff_xhci()` |
//! | reset | [`Hub::reset_port`](hub::Hub::reset_port), [`enumerate::port_init`] (port reset → Default → Address) | `hub_port_reset()`, `hub_port_init()` |
//! | configure | [`enumerate::configure`] / [`set_configuration`](enumerate::set_configuration); [`Hub::configure`](hub::Hub::configure); class `probe` + `start` | `usb_new_device()`, `usb_set_configuration()`, `hub_configure()`, `usb_kbd_probe()`, `storage_probe()` |
//! | start | [`Hub::activate`](hub::Hub::activate) (power the ports, collect change bits); class `submit` | `hub_activate(HUB_INIT)`, `usb_submit_urb()` |
//! | stop | [`HostController::cancel`], [`enumerate::disconnect`], [`Hub::disable_port`](hub::Hub::disable_port) | `usb_kill_urb()`, `usb_disconnect()`, `hub_port_disable()` |
//! | recover | [`Hub::port_event`](hub::Hub::port_event) (over-current, warm reset of SS.Inactive), [`port_init`](enumerate::port_init) with `existing` (reset and verify), [`clear_halt`](enumerate::clear_halt), [`BulkOnly::reset_recovery`](class::storage::BulkOnly::reset_recovery) | `port_event()`, `usb_reset_and_verify_device()`, `usb_clear_halt()`, `usb_stor_Bulk_reset()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (after the HCD is running):
//!   root = Hub::root(&host)
//!   changed = root.activate(&mut host, hal, &cfg, &mut scratch).await?    // hub_activate
//!
//! hub event loop (one task; woken by host.take_port_changes() or a hub's
//! status-change interrupt transfer, decoded with hub.irq(..) -> HubIrq):
//!   for port in changed ports:
//!     ev = hub.port_event(&mut host, hal, &cfg, &mut scratch, port, pending).await?
//!     if ev.connect_change:
//!       if a child is there: enumerate::disconnect(..)
//!       match enumerate::port_connect(hub, &mut host, hal, &cfg, &mut scratch, port, ev.status, ev.change).await? {
//!         Connect::Device(mut dev) => {
//!           let config = enumerate::configure::<_, _, _, 8, 16, 512>(&mut host, hal, &cfg, &mut dev, &mut scratch).await?;
//!           if dev.is_hub()  { Hub::configure(.., &dev, hub, ..).await?.activate(..).await? }
//!           if let Some(k) = BootInterface::probe(&config, 0) { k.start(..).await?; k.submit(..)? }
//!           if let Some(mut s) = BulkOnly::probe(&config) { s.get_max_lun(..).await?; ... }
//!         }
//!         Connect::Nothing => {}
//!       }
//!
//! data path (wherever the host lives):
//!   host.poll(hal) (Polled::Backpressure: take completions, poll again);
//!   while let Some(c) = host.take_completion(dev, ep) {
//!     match class::hid::resubmit_after(&c.status) { Some(true) => keyboard.report(&bytes), .. }
//!   }
//!   storage: s.command(&mut host, hal, &cfg, &dev, &mut iobuf, lun, &cdb, Data::In(seg)).await?
//! ```
//!
//! ## Not implemented
//!
//! Suspend/resume and remote wakeup (`usb_port_suspend`/`resume`,
//! autosuspend), USB-PERSIST beyond the decision, the full HID
//! report-descriptor parser, CB/CBI storage,
//! `unusual_devs.h`, OTG, wireless USB, and LEDs. See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "usb";

#[cfg(test)]
extern crate std;

pub mod class;
pub mod config;
pub mod ctrl;
pub mod enumerate;
pub mod error;
pub mod host;
pub mod hub;
pub mod lpm;
pub mod port;
pub mod quirks;
pub mod wire;

#[cfg(kani)]
mod proofs;

#[cfg(feature = "hid")]
pub use class::hid::{BootInterface, BootKind, Keyboard};
#[cfg(feature = "storage")]
pub use class::storage::{BulkOnly, CommandStatus, Data, StorageFlags};
pub use config::{
    CommonEndpoints, ConfigItem, ConfigParser, Configuration, Notice, ParseContext,
    common_endpoints,
};
pub use ctrl::{Config, EnumPolicy, PortQuirks, Retries, Timeouts};
pub use enumerate::{Connect, Device, DeviceState};
pub use error::{BadHub, Error, ErrorExt, Fault, Invalid, Protocol, Result, Unsupported, Wait};
pub use host::{
    Completion, DeviceHandle, EndpointInfo, HostController, HubInfo, IsochStart, Polled, PortOp,
    Topology, Transfer, TransferError, TransferFlags,
};
pub use hub::{Hub, HubIrq, HubKind, PortEvent};
pub use port::{Debounce, DebounceStep, PortMachine};
pub use quirks::{HubQuirks, Quirks};
pub use wire::ch9::{DescriptorHeader, DescriptorHeaders};
pub use wire::{SetupPacket, Speed};
