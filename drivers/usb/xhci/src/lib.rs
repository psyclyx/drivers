//! # halos-xhci
//!
//! A pure, `no_std`, allocation-free reimplementation of the Linux xHCI
//! (USB 3 host controller) driver over [`hw`]: the hardware knowledge
//! of `drivers/usb/host/xhci*.c` (register map, initialisation order,
//! TRB and context layouts, timeouts, error recovery, quirks) as a state
//! machine over caller-owned memory, with every effect behind a trait the
//! caller implements.
//!
//! What this crate is **not**: a USB core. It knows nothing about hubs or
//! class drivers; with feature `usb`, `hcd` implements `halos-usb`'s
//! `HostController` (the URB layer) over it. It enumerates a device far enough to run control
//! and bulk/interrupt transfers on it and hands everything else to a USB
//! stack on top.
//!
//! ## Layers
//!
//! | Module    | Contents |
//! |-----------|----------|
//! | [`regs`]  | Capability, operational, port, runtime, doorbell registers; extended capabilities; port protocol map. |
//! | [`wire`]  | TRBs (all transfer, command and event types), Slot/Endpoint/Input Control contexts at 32 and 64 bytes, ERST entries, TD Size arithmetic, USB chapter 9 descriptors. Pure encode/decode, usable alone. |
//! | [`ring`]  | Segmented TRB rings with Link TRBs and the event ring consumer over a [`DmaBuffer`](hw::DmaBuffer). |
//! | [`mem`]   | DCBAA, scratchpad array, Device and Input context views. |
//! | [`ctrl`]  | `Config`/`Timeouts`; `async` control path: BIOS handoff, halt/reset/init/run, the command ring and every command, root hub ports, control transfers. |
//! | [`xfer`]  | Sync data path: queueing bulk/interrupt/control TDs, completing Transfer Events, the interrupter / event ring service loop, doorbells. |
//! | [`quirks`]| Linux `xhci_pci_quirks()` as a `const` table read by [`quirks_for`] (keyed on `PciKey` and HCIVERSION), the flag set as a `hw::flags!`, and the behaviour each flag changes here. |
//! | `hcd`   | (feature `usb`) `XhciHost`: `halos-usb`'s `HostController` over this crate. |
//!
//! ## Who owns what
//!
//! The caller implements three traits from `halos-hw`: [`Mmio`](hw::Mmio)
//! over the controller's BAR, [`DmaBuffer`](hw::DmaBuffer) over memory
//! the device can reach, and [`Hal`](hw::Hal) for the clock, sleeping,
//! barriers and logging. Every mutable piece of driver state is a value the
//! caller owns and can protect however it likes; each type is generic over
//! exactly the caller types it touches (`M: Mmio`, `D: DmaBuffer`):
//!
//! * [`Controller<M>`](ctrl::Controller): the register region, the parsed
//!   capabilities, the port map and the quirks. Immutable after
//!   construction; all methods take `&self`. Shared freely. There is no
//!   cached lifecycle state: USBSTS (`HCH`, `CNR`, `HCE`) is authoritative
//!   and read when it matters. For cancellable resets retain the
//!   [`HostReset`] or [`PortReset`] object until completion, serializing
//!   access to that controller or port.
//! * [`CommandRing<D>`](ctrl::CommandRing): owned by the control path (one
//!   task). The async command methods on `Controller` take `&mut` to it.
//! * [`Interrupter<M, D>`](xfer::Interrupter): one per interrupt vector,
//!   owned by that vector's handler. Produces [`Event`]s.
//! * [`TransferRing<D>`](xfer::TransferRing): one per endpoint, owned by
//!   whoever submits to that endpoint (the USB core's endpoint object). The
//!   interrupt handler does not touch it; it forwards the endpoint's
//!   [`TransferEvent`]s to the owner, who calls
//!   [`complete`](xfer::TransferRing::complete).
//! * [`Dcbaa`], [`Scratchpad`],
//!   [`DeviceContext`], [`InputContext`]:
//!   memory the controller reads; owned by whoever manages slots.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. Events are plain `Copy` values. The one piece
//! of cross-context plumbing the kernel provides is a way to move an event
//! from the interrupt handler to the owner of the ring it concerns: a
//! bounded channel, a per-slot mailbox, a wait queue. The async functions
//! here accept that as a closure,
//! `&mut impl FnMut() -> Option<CommandCompletionEvent>`, polled between
//! sleeps.
//!
//! Memory ordering is the driver's job: every TRB handed to the controller
//! and every doorbell write issues the [`Fence::DmaWrite`](hw::Fence)
//! Linux's `wmb()`/`writel()` imply, and every event read the
//! `Fence::DmaRead` of its `rmb()`. The caller only implements the fences.
//!
//! ## Waiting
//!
//! Data-path methods never wait. Control-path methods are `async fn` and
//! yield only through [`Sleep::sleep`](hw::Sleep::sleep); every wait is
//! bounded by a [`Timeouts`] value taken from Linux, carried in
//! [`Config::timeouts`](ctrl::Config::timeouts).
//!
//! ## Lifecycle
//!
//! The stages every driver in this workspace shares, in xHCI's words:
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (reads the capability registers; writes nothing) | `xhci_gen_setup()`, `xhci_setup_port_arrays()` |
//! | handoff | [`bios_handoff`](ctrl::Controller::bios_handoff) | `quirk_usb_handoff_xhci()` |
//! | reset | [`halt`](ctrl::Controller::halt) + [`reset`](ctrl::Controller::reset), then [`init_pci`](ctrl::Controller::init_pci) (Intel port routing, ASMedia flow control) | `xhci_halt()`, `xhci_reset()`, `usb_enable_intel_xhci_ports()`, `usb_asmedia_modifyflowcontrol()` |
//! | configure | [`program`](ctrl::Controller::program), [`Interrupter::program`](xfer::Interrupter::program) | `xhci_init()`, `xhci_add_interrupter()` |
//! | start | [`run`](ctrl::Controller::run) | `xhci_run()` |
//! | suspend | [`Controller::suspend_ports`] then [`Controller::suspend`] | `xhci_bus_suspend` and `xhci_suspend` |
//! | resume | [`Controller::resume`] then [`Controller::resume_ports`] after a retained restore | `xhci_resume` and `xhci_bus_resume` |
//! | stop | [`stop`](ctrl::Controller::stop) | `xhci_stop()` / `xhci_shutdown()` |
//! | recover | [`take_irq`](ctrl::IrqHandle::take_irq) = `ControllerError` → halt, reset, configure, run; [`abort_command_ring`](ctrl::Controller::abort_command_ring) for a stuck command | `xhci_irq()` HCE path, `xhci_abort_cmd_ring()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   ctrl = Controller::new(bar, Config::for_pci(PciKey::read_from(&pci_config), hciversion)?)?
//!   ctrl.bios_handoff(hal, force).await?            // once, before anything else
//!   ctrl.halt(hal).await?; ctrl.reset(hal).await?    // xhci_gen_setup
//!   ctrl.init_pci(hal, &pci_config).await?           // after every reset: Intel port routing, ASMedia
//!   allocate: Dcbaa, Scratchpad (+ page buffers), CommandRing, EventRing + ERST
//!   ctrl.program_checked(hal, &dcbaa, &cmd_ring)?    // xhci_init
//!   intr0.program(hal, write_hi_lo)
//!   ctrl.run(hal, &intr0, 40_000).await?            // xhci_run
//!
//! interrupt handler (owns intr0 and irq = ctrl.irq_handle(bar, msi), made once):
//!   match irq.take_irq() {
//!     Events => for ev in intr0.events(hal) { route(ev) }   // drop publishes ERDP
//!     ControllerError => schedule halt + reset
//!     NotOurs | Gone => ...
//!   }
//!   route: Transfer(e)         -> owner of (e.slot_id, e.ep_id): ring.complete(&e)
//!          CommandCompletion(e)-> control task's mailbox
//!          PortStatusChange{..}-> hub task: ctrl.port(id).status(), clear_changes()
//!
//! enumeration (control task, owns cmd_ring, ep0 ring, contexts):
//!   port.reset(hal).await?; slot = ctrl.enable_slot(..).await?
//!   dcbaa.set(slot, out_ctx.bus_addr()); input.prepare_address(&slot_ctx, &ep0_ctx)
//!   ctrl.address_device(.., bsr = true).await?        // "new scheme": context only
//!   ctrl.control_transfer(.., GET_DESCRIPTOR(8)).await?
//!   input.prepare_address_update(ep0.dequeue_pointer())   // EP0 ring has moved: xhci_copy_ep0_dequeue_into_input_ctx
//!   ctrl.address_device(.., bsr = false).await?
//!   input.prepare_ep0_max_packet(&out.endpoint(1), mps); ctrl.evaluate_context(..).await?  // FS only
//!   ... descriptors, input.prepare_configure(..), ctrl.configure_endpoint(..).await?
//!
//! data path (owner of an endpoint ring):
//!   ring.queue_bulk(hal, &req)?; doorbells.ring(hal, slot, dci, 0)
//!   on forwarded TransferEvent: match ring.complete(&ev) { Done(td) => .., Stopped{..} => .., .. }
//! ```
//!
//! ## Isochronous streams
//!
//! [`TransferRing::queue_isoch_batch`] validates a nonempty series and
//! publishes all TDs at once. With `usb`, `XhciHost::isoch_timing`
//! reports the negotiated interval, payload and [`wire::IsochWindow`].
//! `XhciHost::submit_isoch_batch` assigns Frame IDs or SIA, limits
//! interrupt suppression and rings one doorbell for the entire series.
//! A mid-TD error can leave hardware owning the tail. Keep mappings
//! pinned until the matching terminal event or completed cancellation.
//!
//! ## Power management and delegated rings
//!
//! [`power`] covers both USB buses, the controller's saved register
//! image, retained resume and reset after lost power. [`lpm`] translates
//! device latencies to USB 2 L1 and USB 3 U1/U2 settings. With the `usb`
//! feature the host also orders slot MEL changes and endpoint stops.
//! Give external isochronous producers exclusive use of a fresh ring
//! with `XhciHost::lend_isoch` and a dedicated [`Secondary`] event ring.
//! Reclaim both before suspend or reconfiguration.
//!
//! ## Not implemented
//!
//! Secondary stream arrays (primary arrays: `wire::StreamContext`,
//! `stream_sizing`), extended isochronous burst counts,
//! multi-segment externally consumed event rings, the Debug
//! Capability, bandwidth accounting (`XHCI_SW_BW_CHECKING`) and the TT fields
//! beyond what the slot context carries. See the README for the full list.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "xhci";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
#[cfg(feature = "usb")]
pub mod hcd;
pub mod lpm;
pub mod mem;
pub mod power;
pub mod quirks;
pub mod regs;
pub mod ring;
pub mod wire;
pub mod xfer;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    CommandContext, CommandRing, CommandToken, Config, Controller, Detected, Handoff, HostReset,
    Irq, IrqHandle, PciSetup, Port, PortReset, PortRouting, PortStatus, Retries, Timeouts,
    switch_intel_ports,
};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use mem::{Dcbaa, DeviceContext, InputContext, Scratchpad};
pub use power::{PortSet, Resume, SavedState, SuspendedPorts};
pub use quirks::{Quirks, quirks_for};
pub use regs::{Capabilities, LinkState, PortMap, Portsc, ProtocolCap, Speed};
pub use ring::{EventRing, RingIndex, TRB_SEGMENT_SIZE, TRBS_PER_SEGMENT, TrbRing};
pub use wire::{Command, CommandCompletionEvent, CompletionCode, Event, TransferEvent, Trb};
pub use xfer::{
    BulkRequest, CancelAction, Completion, ControlRequest, Doorbells, Drained, Events, Interrupter,
    Recovery, Secondary, TdDone, TransferRing,
};
