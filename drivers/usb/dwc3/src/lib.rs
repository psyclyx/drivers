//! # halos-dwc3
//!
//! A pure, `no_std`, allocation-free reimplementation of the Linux driver
//! for the Synopsys DesignWare USB3 dual-role controller
//! (`drivers/usb/dwc3`: DWC_usb3, DWC_usb31, DWC_usb32) over [`hw`]: core
//! bring-up, the event buffer, the dual-role switch, and device ("gadget")
//! mode with its endpoint commands, TRB rings and control endpoint, plus
//! the PCI glue tables of `dwc3-pci.c` and `dwc3-haps.c`.
//!
//! In host role the controller *is* an xHCI: dwc3 only selects the role
//! and hands the xHCI register window ([`Controller::xhci_window`]) and the
//! `xhci-plat` properties ([`XhciHandoff`]) to the caller, whose xHCI
//! driver (`halos-xhci` or its own) drives it. There is no driver-to-driver
//! dependency.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | The global, device and OTG registers (`core.h`) as a `hw::regs!` map with Linux's names. |
//! | [`wire`] | TRBs and ring index arithmetic, event buffer entries, endpoint/generic command encodings (`DEPCFG`), the IP/revision and GHWPARAMS decode with Linux's derived arithmetic (NUMP, reference clock, maximum speed), threshold layouts, isochronous (micro)frame arithmetic ([`wire::isoc`]), TX FIFO sizing ([`wire::fifo`]). Pure. |
//! | [`quirks`] | The `snps,*` device properties as a [`Quirks`] set and [`Properties`] values with Linux's defaults; `dwc3_pci_id_table` and `dwc3_haps_id_table` ([`quirks::board_for`]). |
//! | [`ctrl`] | [`Config`]/[`Timeouts`]/[`Retries`], [`Controller`]: attach, `dwc3_core_init()`, the role switch, host hand-off, exit; [`ctrl::soft_reset`]. |
//! | [`event`] | [`EventBuffer`] (the GEVNTCOUNT handshake, a [`Batch`](event::Batch) of events read in place) and [`IrqHandle`]. |
//! | [`gadget`] | [`Gadget`]: every `DEPCMD` (submit/poll + async), connect/disconnect (Run/Stop), device events, the ep0 SETUP/DATA/STATUS machine, endpoint enable/disable/kick/dequeue/halt, the isochronous start ([`Gadget::start_isoc`]), the stream restart ([`Gadget::restart_stream`]), TX FIFO resizing. |
//! | [`ep`] | [`Endpoint`]: one bulk, interrupt or isochronous endpoint's TRB ring and requests (the data path), with bulk streams. |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over the controller's register
//! block (one handle per value below; they may be copies of one mapping),
//! [`DmaBuffer`](hw::DmaBuffer) for the event buffer, ep0's memory and each
//! endpoint's ring, and the `hal` traits.
//!
//! * [`Controller<M>`](Controller) (control context): the core registers,
//!   the configuration, what attach found, the role and lifecycle.
//! * [`EventBuffer<M, D>`](EventBuffer) (the event context): event buffer
//!   0 and its read position. [`IrqHandle<M>`](IrqHandle) (`Clone`, interrupt
//!   context) only reads the count and masks.
//! * [`Gadget<M, D>`](Gadget) (the event context, device role): the device
//!   registers, every endpoint command, the control endpoint and its
//!   memory, the USB device state.
//! * [`Endpoint<D, N>`](Endpoint) (data context, one per endpoint): its TRB
//!   ring and up to `N` requests. It never touches a register; it reaches
//!   the hardware through `&mut Gadget` ([`Gadget::kick`]).
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes `&mut
//! self`. The interrupt handler calls [`IrqHandle::take_irq`], which masks
//! the event interrupt (`GEVNTSIZ.INTMASK`) when there is work; the owner of
//! the [`EventBuffer`] takes a [`Batch`](event::Batch), hands each event to
//! [`Gadget::handle`], forwards [`Handled::Endpoint`] events to the
//! endpoint's owner ([`Endpoint::on_event`]), and drops the batch, which
//! acknowledges the events and unmasks. Endpoint commands share
//! `GUSB2PHYCFG` (Linux clears `SUSPHY`/`ENBLSLPM` around each at USB 2
//! speeds), so they all go through the one `&mut Gadget`, as Linux issues
//! them under `dwc->lock`.
//!
//! Memory ordering is the driver's: a TRB's control word (with `HWO`) is
//! written after a [`Fence::DmaWrite`](hw::Fence) and synced for the device;
//! every `DEPCMD` write is preceded by a write fence; a batch syncs the
//! event range for the CPU and fences (`DmaRead`) before reading it; a
//! completed TRB is synced for the CPU before it is read.
//!
//! ## Waiting
//!
//! [`Endpoint::queue`], [`Endpoint::on_event`], [`Gadget::kick`],
//! [`Gadget::submit`]/[`Gadget::poll`], [`EventBuffer::batch`] and
//! [`IrqHandle::take_irq`] never wait. Everything else that waits is an
//! `async fn` whose only `Pending` is [`Sleep::sleep`](hw::Sleep::sleep),
//! each wait labelled ([`Wait`]) and bounded by [`Timeouts`] (Linux's
//! values in [`Timeouts::LINUX`]). Linux spins on `DEPCMD.CMDACT` (5000
//! reads) and `DGCMD.CMDACT` (500); here those are sleeping polls with a
//! microsecond interval.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (GSNPSID, VER_NUMBER, GHWPARAMS, dr_mode, maximum speed; no writes); [`Config::for_pci`] | `dwc3_core_probe()` to `dwc3_check_params()`, `dwc3_pci_probe()` |
//! | handoff | [`Controller::start`] / [`set_role`](Controller::set_role) to [`Role::Host`]: root ports powered off, [`XhciHandoff`] | `dwc3_core_init_mode()`, `dwc3_host_init()` |
//! | reset | [`ctrl::soft_reset`] (`DCTL.CSFTRST`); `GCTL.CORESOFTRESET` in a role switch | `dwc3_core_soft_reset()`, `__dwc3_set_mode()` |
//! | configure | [`Controller::init`] (PHY interfaces, GCTL, clocks, GUCTL*, thresholds, event buffer); [`Gadget::enable`] | `dwc3_core_init()`, `__dwc3_gadget_ep_enable()` |
//! | start | [`Gadget::connect`] (`DEPSTARTCFG`, ep0, first SETUP TRB, DEVTEN, Run/Stop) | `dwc3_gadget_soft_connect()` |
//! | stop | [`Gadget::disconnect`], [`Controller::exit`] | `dwc3_gadget_soft_disconnect()`, `dwc3_core_exit_mode()` |
//! | recover | [`Irq::Overflow`] / [`Fault::EventCount`] → [`Controller::escalation`] = re-init (at most [`Retries::err_recovery`] in a row) | `dwc3_err_recovery_work()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (PCI function in dwc3_pci_id_table, or a platform device with its properties):
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?        // or Config::new(Properties { .. })
//!   ctrl = Controller::new(bar0, cfg)?
//!   ev   = EventBuffer::new(bar0, dma(4096), ctrl.detected().imod_interval)?
//!   irq  = ev.irq_handle(bar0)                               // for the interrupt handler
//!   ctrl.init(hal, &mut ev).await?                           // dwc3_core_init
//!   match ctrl.start(hal, &mut ev).await? {                  // dwc3_core_init_mode
//!     RoleChange::Host(h) => { xhci = xhci::Controller::new(ctrl.xhci_window(), ..)?; ..; ctrl.host_started_checked()? }
//!     RoleChange::Device  => { g = ctrl.gadget(bar0, dma(2048))?; g.connect(hal, &mut ev).await? }
//!   }
//!
//! interrupt:   if irq.take_irq() == Irq::Events { wake the event task }
//! event task:  for e in ev.batch(hal)? { match g.handle(hal, e).await? {
//!                Handled::Setup(s)    => gadget driver decides; g.reply(hal, Reply::In { .. } | Status | Stall).await?
//!                Handled::Endpoint(e) => { u = owner_of(e.ep).on_event(&e, &mut complete);
//!                  if u.start_isoc   { g.start_isoc(hal, &mut ep, &mut complete).await? }   // XferNotReady: the frame
//!                  if u.end_transfer { g.end_transfer(hal, &mut ep).await? }             // isochronous ring ran dry
//!                  if u.restart      { g.kick(hal, &mut ep)? }                          // next stream / delayed start
//!                  if u.nostream     { after Timeouts::nostream_restart: g.restart_stream(hal, &mut ep).await? } }
//!                Handled::Reset | Handled::Disconnected => g.flush(hal, &mut ep, &mut complete).await? for each ep
//!                Delegated::SetConfiguration => ep = Endpoint::new(dma(4096), desc, burst)?;   // .with_streams()? for a stream bulk endpoint
//!                                               g.enable(hal, &mut ep).await?   // after g.check_config(in_eps)? with tx-fifo-resize
//!                _ => {} } }                                   // dropping the batch acks and unmasks
//! data path:   ep.queue(hal, &Request::new(&segs, cookie))?; g.kick(hal, &mut ep)?   // streams: Request::on_stream(id, is_last)
//!              isochronous: queued before XferNotReady, kick says IsocWait; IsocStart => g.start_isoc(..)
//! role switch: g.disconnect(hal, &mut ev, &mut deliver).await?; ctrl.set_role(hal, Role::Host, &mut ev).await?
//! ```
//!
//! ## Interrupted resets and role changes
//!
//! Quiesce the outgoing role and synchronize its interrupt before
//! switching. Keep clocks and event DMA available throughout. Retry
//! [`Controller::init`] after cancellation, or use
//! [`Controller::switching_to`] to retry an interrupted role change.
//! [`Controller::suspending_host`] identifies a suspended future that
//! must complete before gating clocks. Use [`Controller::exit_checked`]
//! after stopping the active owner. After an external reset and DMA
//! isolation, [`Controller::after_reset`] permits a fresh initialization.
//!
//! [`Gadget::starting`] tracks a cancelled connection. Retry
//! [`Gadget::connect`] or call [`Gadget::disconnect`] with the same
//! event buffer. The startup owns EP0 commands until one of these calls
//! completes. Retain EP0 memory across timeouts and cancellation.
//!
//! ## Power and external DMA
//!
//! A retained host calls [`Controller::suspend_host`] after quiescing
//! xHCI and [`Controller::resume_host`] once clocks return. A wrapper
//! providing its own PHY handshake may manage those registers instead.
//! For power loss use [`Gadget::suspend`] after disabling the endpoints
//! and [`Gadget::resume`] after reinitializing the core and event ring.
//! [`Gadget::remote_wakeup`] requests recovery. SuperSpeed functions can
//! defer their wake notifications with [`Gadget::function_wakeup`].
//! [`Offload`] reserves a bulk endpoint for another DMA engine. The
//! bridge owns that endpoint's transfer ring and any extra event rings.
//!
//! [`Gadget::dequeue`] defers interrupting End Transfer commands while
//! an incoming SETUP could block them. EP0 releases the queue after it
//! arms a new SETUP TRB. Continue delivering [`Handled::Endpoint`] events
//! until [`Endpoint::end_pending`] clears. Keep DMA mappings pinned
//! through a command error, timeout or cancelled future. For silent end,
//! retry [`Gadget::flush`] or [`Gadget::disable`] until it succeeds.
//!
//! ## Not implemented
//!
//! Multiple ordinary gadget event rings, the OTG block's ID-pin
//! state machine, hibernation and the ULPI PHY bus.
//! Platform-specific clocks, PHYs and glue are separate owners. See
//! the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "dwc3";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod ep;
pub mod error;
pub mod event;
pub mod gadget;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Config, Controller, Detected, Escalation, Retries, Role, RoleChange, State, Timeouts,
    XhciHandoff, XhciProps,
};
pub use ep::{Completion, Endpoint, EpUpdate, Request, RequestShape, Status, TrbFlags};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use event::{EventBuffer, Irq, IrqHandle};
pub use gadget::{
    ClearHalt, Delegated, Ep0Done, Ep0Phase, Gadget, GadgetInfo, GadgetState, Handled, IsocStart,
    Kick, Offload, Reply, Setup, UsbState,
};
pub use quirks::{Board, DrMode, IncrBurst, Properties, Quirks};
pub use wire::{CmdStatus, DepEvt, DevEvent, EpCmd, EpEvent, Event, LinkState, Trb, Version};
