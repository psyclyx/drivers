//! [`HostController`] over `pure-xhci`: the part of Linux's `xhci.c`
//! (`xhci_alloc_dev`, `xhci_address_device`, `xhci_check_bandwidth`,
//! `xhci_update_hub_device`, `xhci_endpoint_reset`, `xhci_urb_enqueue`,
//! `xhci_urb_dequeue`, `xhci_free_dev`) and `xhci-hub.c`
//! (`xhci_get_port_status`, `xhci_hub_control`) that turns the USB core's
//! requests into xHCI commands, rings and PORTSC accesses.
//!
//! The caller brings the controller up with `pure-xhci` (handoff, halt,
//! reset, `program`, `run`) and then hands the running pieces to
//! [`XhciHost::new`] together with the memory for every device it may
//! address: one [`SlotMemory`] per device (output and input context, the
//! EP0 ring and `EPS` endpoint rings). Nothing is allocated afterwards; a
//! disabled slot's memory is reused by the next device.
//!
//! Event routing (Linux `xhci_handle_event`) happens in
//! [`poll`](HostController::poll) and inside every wait: Transfer Events
//! go to their endpoint ring and become [`Completion`]s in a fixed queue,
//! Command Completion Events to the command waiter, Port Status Change
//! Events to the port-change set.
//!
//! Choices that differ from Linux, all for the lack of a background
//! context: transfer rings are built with no soft retries, so a USB
//! Transaction Error halts the endpoint and is reported (Linux retries it
//! with a soft Reset Endpoint from the event handler); a halted bulk or
//! interrupt endpoint is reset when the core clears the halt
//! ([`reset_endpoint`](HostController::reset_endpoint)), a halted EP0 at
//! the end of the failed control transfer; [`reset_endpoint`](HostController::reset_endpoint)
//! on an endpoint that is not halted does nothing (Linux drops and re-adds
//! it to reset the data toggle). Command waits use the controller's own
//! `Timeouts::command` bound; control transfers use the core's.

use core::time::Duration;

use hw::{Barrier, BusAddr, Diag, DmaBuffer, Mmio, Segment, Sleep, Timeout};
use usb::host::{
    Completion, DeviceHandle, EndpointInfo, HostController, HubInfo, IsochStart, Polled, PortOp,
    Topology, Transfer, TransferError,
};
use usb::wire::ch9::{SetupPacket, Speed};
use usb::wire::hub::{PortChange, PortStatus, link_state, port_feature};

use crate::ctrl::{CommandContext, CommandRing, Controller};
use crate::mem::{Dcbaa, DeviceContext, InputContext};
use crate::quirks::Quirks as XQuirks;
use crate::regs::{LinkState, Portsc, Speed as XSpeed};
use crate::wire::context::HostInfo;
use crate::wire::usb as xusb;
use crate::wire::{
    Command, CommandCompletionEvent, CompletionCode, EndpointContext, Event, SlotContext,
    SlotState, StreamContext, TransferEvent, dci, stream_sizing,
};
use crate::xfer::{
    BulkRequest, CancelAction, Completion as XCompletion, ControlRequest, Interrupter,
    IsochRequest, Recovery, TdDone, TransferRing,
};

/// Completions an [`XhciHost`] holds before the caller takes them, by
/// default (its `Q`).
pub const COMPLETION_QUEUE: usize = 64;
/// Command completions held for the command waiter.
const MAILBOX: usize = 8;

/// Memory for one device, handed over at construction (what Linux
/// allocates in `xhci_alloc_virt_device` and `xhci_endpoint_init`).
#[derive(Debug)]
pub struct SlotMemory<D, const EPS: usize> {
    /// Output device context: `32 * context size` bytes, 64-byte aligned.
    pub output: D,
    /// Input context: `33 * context size` bytes, 64-byte aligned.
    pub input: D,
    /// EP0's transfer ring.
    pub ep0_ring: D,
    /// Transfer rings for up to `EPS` non-control endpoints.
    pub rings: [D; EPS],
}

/// What [`XhciHost::into_parts`] gives back: what [`XhciHost::new`] took.
#[derive(Debug)]
pub struct HostParts<M, D, const SLOTS: usize, const EPS: usize> {
    /// The controller.
    pub ctrl: Controller<M>,
    /// The command ring.
    pub commands: CommandRing<D>,
    /// Interrupter 0.
    pub intr: Interrupter<M, D>,
    /// The DCBAA.
    pub dcbaa: Dcbaa<D>,
    /// Every slot's memory.
    pub memory: [SlotMemory<D, EPS>; SLOTS],
}

/// A configured non-control endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Ep {
    /// Endpoint address; 0 = unused.
    address: u8,
    dci: u8,
    max_packet: u16,
    /// Halted with this TR Dequeue (and stream) to restore
    /// (`Recovery::ResetEndpoint`).
    halted: Option<(BusAddr, bool, u16)>,
    /// An isochronous endpoint.
    isoch: bool,
    /// The Endpoint Context's Max Burst Size (SuperSpeed `bMaxBurst`).
    max_burst: u8,
    /// The companion's MaxStreams exponent (0: no streams).
    max_streams_exp: u8,
    /// Stream IDs `1..=streams` allocated; 0 for a plain ring.
    streams: u16,
    /// With streams: the ring slot whose buffer holds the Stream Context
    /// Array, and the slot of stream 1 (stream `s` uses `first_stream + s - 1`).
    array: u8,
    first_stream: u8,
}

impl Ep {
    /// The ring slot carrying `stream` (0 for a plain endpoint at slot `own`).
    const fn ring_for(&self, own: usize, stream: u16) -> Option<usize> {
        if self.streams == 0 {
            if stream == 0 { Some(own) } else { None }
        } else if stream == 0 || stream > self.streams {
            None
        } else {
            Some(self.first_stream as usize + stream as usize - 1)
        }
    }
    /// Does this endpoint use ring slot `k` (it sits at slot `own`)?
    const fn uses(&self, own: usize, k: usize) -> bool {
        self.address != 0
            && (own == k
                || (self.streams > 0
                    && (k == self.array as usize
                        || (k >= self.first_stream as usize
                            && k < self.first_stream as usize + self.streams as usize))))
    }
}

/// One slot's state and memory.
#[derive(Debug)]
struct Slot<D, const EPS: usize> {
    /// xHCI Slot ID; 0 = free.
    id: u8,
    speed: XSpeed,
    context: SlotContext,
    ep0_max_packet: u16,
    out: DeviceContext<D>,
    input: InputContext<D>,
    ep0: TransferRing<D>,
    ep0_halted: Option<(BusAddr, bool, u16)>,
    rings: [TransferRing<D>; EPS],
    eps: [Ep; EPS],
}

/// Where events go between the interrupter and their waiters: `Q`
/// completions and [`MAILBOX`] command completions. Neither ever drops:
/// an event that does not fit stays on the event ring
/// ([`Interrupter::drain_while`]) until there is room.
#[derive(Debug)]
struct Inbox<const Q: usize> {
    queue: [Option<Completion>; Q],
    queued: usize,
    commands: [Option<CommandCompletionEvent>; MAILBOX],
    port_changes: u64,
}

impl<const Q: usize> Inbox<Q> {
    const fn new() -> Self {
        Self {
            queue: [None; Q],
            queued: 0,
            commands: [None; MAILBOX],
            port_changes: 0,
        }
    }
    const fn is_full(&self) -> bool {
        self.queued == Q
    }
    /// Queue `c`; the caller checked [`is_full`](Self::is_full).
    fn push(&mut self, c: Completion) {
        debug_assert!(!self.is_full());
        if let Some(s) = self.queue.get_mut(self.queued) {
            *s = Some(c);
            self.queued += 1;
        }
    }
    fn take(&mut self, pred: impl Fn(&Completion) -> bool) -> Option<Completion> {
        let i = self.queue[..self.queued]
            .iter()
            .position(|c| c.as_ref().is_some_and(&pred))?;
        let c = self.queue[i].take();
        self.queue.copy_within(i + 1..self.queued, i);
        self.queued -= 1;
        self.queue[self.queued] = None;
        c
    }
    /// Keep a command completion; `false` (leave it on the ring) when the
    /// mailbox is full.
    fn push_command(&mut self, c: CommandCompletionEvent) -> bool {
        match self.commands.iter_mut().find(|s| s.is_none()) {
            Some(s) => {
                *s = Some(c);
                true
            }
            None => false,
        }
    }
    fn pop_command(&mut self) -> Option<CommandCompletionEvent> {
        let c = self.commands[0].take()?;
        self.commands.copy_within(1.., 0);
        self.commands[MAILBOX - 1] = None;
        Some(c)
    }
}

/// The USB core's host controller over a running xHCI controller.
#[derive(Debug)]
pub struct XhciHost<
    M: Mmio,
    D: DmaBuffer,
    const SLOTS: usize,
    const EPS: usize,
    const Q: usize = COMPLETION_QUEUE,
> {
    ctrl: Controller<M>,
    commands: CommandRing<D>,
    intr: Interrupter<M, D>,
    dcbaa: Dcbaa<D>,
    slots: [Slot<D, EPS>; SLOTS],
    inbox: Inbox<Q>,
    next_token: u32,
}

/// `xhci-hub.c` `xhci_get_port_status`: PORTSC to the ch11 wPortStatus /
/// wPortChange pair, with the USB 2 (`xhci_get_usb2_port_status`) or USB 3
/// (`xhci_get_usb3_port_status`, `xhci_hub_report_usb3_link_state`)
/// specific bits. `speed` is the port's decoded device speed.
#[must_use]
pub fn port_status_from_portsc(
    portsc: Portsc,
    usb3: bool,
    speed: XSpeed,
) -> (PortStatus, PortChange) {
    let mut st = 0u16;
    let mut ch = 0u16;
    if portsc.is_set(Portsc::CSC) {
        ch |= PortChange::CONNECTION;
    }
    if portsc.is_set(Portsc::PEC) {
        ch |= PortChange::ENABLE;
    }
    if portsc.is_set(Portsc::OCC) {
        ch |= PortChange::OVERCURRENT;
    }
    if portsc.is_set(Portsc::PRC) {
        ch |= PortChange::RESET;
    }
    if portsc.is_set(Portsc::CCS) {
        st |= PortStatus::CONNECTION;
        // xhci_port_speed: LS and HS bits; full speed is the default.
        match speed {
            XSpeed::Low => st |= PortStatus::LOW_SPEED,
            XSpeed::High => st |= PortStatus::HIGH_SPEED,
            _ => {}
        }
    }
    if portsc.is_set(Portsc::PED) {
        st |= PortStatus::ENABLE;
    }
    if portsc.is_set(Portsc::OCA) {
        st |= PortStatus::OVERCURRENT;
    }
    if portsc.is_set(Portsc::PR) {
        st |= PortStatus::RESET;
    }
    let pls = portsc.link_state();
    if usb3 {
        if portsc.is_set(Portsc::PLC) && pls != LinkState::Resume {
            ch |= PortChange::LINK_STATE;
        }
        if portsc.is_set(Portsc::WRC) {
            ch |= PortChange::BH_RESET;
        }
        if portsc.is_set(Portsc::CEC) {
            ch |= PortChange::CONFIG_ERROR;
        }
        if portsc.is_set(Portsc::PP) {
            st |= PortStatus::SS_POWER;
        }
        // xhci_hub_report_usb3_link_state.
        let raw = (portsc.get(Portsc::PLS) as u16) << 5;
        let ls = if portsc.is_set(Portsc::CAS) {
            st |= PortStatus::CONNECTION;
            if matches!(pls, LinkState::ComplianceMode | LinkState::Inactive) {
                raw
            } else {
                link_state::COMP_MOD
            }
        } else if pls == LinkState::Resume {
            link_state::U3
        } else {
            raw
        };
        st |= ls & link_state::MASK;
    } else if portsc.is_set(Portsc::PP) {
        st |= PortStatus::POWER;
        match pls {
            LinkState::U3 => st |= PortStatus::SUSPEND,
            LinkState::U2 => st |= PortStatus::L1,
            _ => {}
        }
    }
    (PortStatus(st), PortChange(ch))
}

const fn to_xspeed(s: Speed) -> XSpeed {
    match s {
        Speed::Low => XSpeed::Low,
        Speed::Full => XSpeed::Full,
        Speed::High => XSpeed::High,
        Speed::Super => XSpeed::Super,
        Speed::SuperPlus => XSpeed::SuperPlus,
    }
}

/// A completion code as the core's transfer status (`xhci_td_cleanup`'s
/// `-EPIPE`/`-EOVERFLOW`/`-EPROTO` mapping in `xhci-ring.c`).
const fn status_of(code: CompletionCode) -> Result<(), TransferError> {
    match code {
        CompletionCode::Success | CompletionCode::ShortPacket => Ok(()),
        CompletionCode::StallError => Err(TransferError::Stall),
        CompletionCode::BabbleDetectedError => Err(TransferError::Babble),
        CompletionCode::UsbTransactionError | CompletionCode::SplitTransactionError => {
            Err(TransferError::TransactionError)
        }
        c => Err(TransferError::Host(c.raw())),
    }
}

fn xerr(e: crate::Error, timeout: Duration) -> TransferError {
    use crate::Error as E;
    use crate::error::{Fault, Invalid};
    match e {
        E::Gone => TransferError::ControllerGone,
        E::Timeout { timeout, .. } => TransferError::Timeout(timeout),
        E::Device(Fault::CommandAborted | Fault::CommandRingStuck) => {
            TransferError::Timeout(Timeout::new(timeout))
        }
        E::Invalid(Invalid::RingFull) => TransferError::Busy,
        E::Device(Fault::Command(code)) => match status_of(code) {
            Err(e) => e,
            Ok(()) => TransferError::Host(code.raw()),
        },
        _ => TransferError::Host(0),
    }
}

fn find_slot<D, const EPS: usize>(slots: &[Slot<D, EPS>], id: u8) -> Option<usize> {
    if id == 0 {
        return None;
    }
    slots.iter().position(|s| s.id == id)
}

/// Route one event (Linux `xhci_handle_event`). `false`: there is no room
/// for what it produces; leave it on the event ring.
fn route<D: DmaBuffer, const EPS: usize, const Q: usize>(
    slots: &mut [Slot<D, EPS>],
    inbox: &mut Inbox<Q>,
    ev: Event,
) -> bool {
    match ev {
        Event::Transfer(t) => route_transfer(slots, inbox, &t),
        Event::CommandCompletion(c) => inbox.push_command(c),
        Event::PortStatusChange { port_id, .. } if port_id < 64 => {
            inbox.port_changes |= 1 << port_id;
            true
        }
        _ => true,
    }
}

/// A Transfer Event to its ring (Linux `handle_tx_event`), its completion
/// to the inbox. `false` before touching the ring when the inbox is full.
#[allow(clippy::many_single_char_names)]
fn route_transfer<D: DmaBuffer, const EPS: usize, const Q: usize>(
    slots: &mut [Slot<D, EPS>],
    inbox: &mut Inbox<Q>,
    t: &TransferEvent,
) -> bool {
    let Some(i) = find_slot(slots, t.slot_id) else {
        return true;
    };
    let s = &mut slots[i];
    let (address, ring, halted, stream) = if t.ep_id == 1 {
        (0, &mut s.ep0, &mut s.ep0_halted, 0)
    } else {
        let Some(e) = s
            .eps
            .iter()
            .position(|e| e.address != 0 && e.dci == t.ep_id)
        else {
            return true;
        };
        let ep = s.eps[e];
        // With streams the event names a TRB on one stream's ring (the
        // event carries no stream ID; Linux looks the TRB up in the
        // stream's address map, `xhci_dma_to_transfer_ring`).
        let (k, stream) = if ep.streams == 0 {
            (e, 0)
        } else {
            let Some(st) = (1..=ep.streams).find(|&st| {
                ep.ring_for(e, st)
                    .is_some_and(|k| s.rings[k].ring().index_of(BusAddr(t.trb_pointer)).is_some())
            }) else {
                return true;
            };
            (ep.ring_for(e, st).unwrap_or(e), st)
        };
        (ep.address, &mut s.rings[k], &mut s.eps[e].halted, stream)
    };
    // A skipped isochronous TD is reported and the same event fed again;
    // if the inbox fills meanwhile the event stays on the ring and the
    // next pass carries on from the TD it reached.
    loop {
        if inbox.is_full() {
            return false;
        }
        let (d, last) = match ring.complete(t) {
            XCompletion::Done(d) => (d, true),
            XCompletion::Skipped(d) => (
                TdDone {
                    transferred: 0,
                    ..d
                },
                false,
            ),
            _ => return true,
        };
        if let Recovery::ResetEndpoint { dequeue, dcs } = d.recovery {
            *halted = Some((dequeue, dcs, stream));
        }
        inbox.push(Completion {
            device: DeviceHandle(s.id),
            endpoint: address,
            token: d.token,
            transferred: d.transferred,
            status: status_of(d.code),
        });
        if last {
            return true;
        }
    }
}

impl<M: Mmio, D: DmaBuffer, const SLOTS: usize, const EPS: usize, const Q: usize>
    XhciHost<M, D, SLOTS, EPS, Q>
{
    /// Take over a *running* controller: its command ring, interrupter 0
    /// and DCBAA (as programmed), and the memory for `SLOTS` devices.
    /// Transfer rings get `trbs_per_segment` TRBs per segment (Linux uses
    /// 256) and as many segments as their buffer holds.
    pub fn new(
        ctrl: Controller<M>,
        commands: CommandRing<D>,
        intr: Interrupter<M, D>,
        dcbaa: Dcbaa<D>,
        memory: [SlotMemory<D, EPS>; SLOTS],
        trbs_per_segment: u32,
    ) -> crate::Result<Self> {
        let csz = ctrl.context_size();
        let quirks = ctrl.quirks();
        // No soft retries: Linux issues the soft Reset Endpoint from its
        // event handler (`EP_SOFT_RESET`); this host has no background
        // context, so a transaction error halts and is reported (the halt
        // rule on `HostController`).
        let soft = 0;
        let hci = ctrl.hci_version();
        let slots = memory.map(|m| -> crate::Result<Slot<D, EPS>> {
            // One pass, no intermediate arrays of `Result`s: an `XhciHost`
            // is large (rings carry their in-flight TD tables) and a
            // bare-metal caller's stack is small.
            let mut err = None;
            let rings =
                m.rings.map(
                    |b| match TransferRing::new(b, trbs_per_segment, quirks, hci) {
                        Ok(r) => Some(r.with_soft_retries(soft)),
                        Err(e) => {
                            err = Some(e);
                            None
                        }
                    },
                );
            if let Some(e) = err {
                return Err(e);
            }
            Ok(Slot {
                id: 0,
                speed: XSpeed::Undefined,
                context: SlotContext::default(),
                ep0_max_packet: 8,
                out: DeviceContext::new(m.output, csz)?,
                input: InputContext::new(m.input, csz)?,
                ep0: TransferRing::new(m.ep0_ring, trbs_per_segment, quirks, hci)?
                    .with_soft_retries(soft),
                ep0_halted: None,
                rings: rings.map(|r| r.unwrap_or_else(|| unreachable!())),
                eps: [Ep::default(); EPS],
            })
        });
        if let Some(Err(e)) = slots.iter().find(|s| s.is_err()) {
            return Err(*e);
        }
        let slots = slots.map(|s| s.unwrap_or_else(|_| unreachable!()));
        Ok(Self {
            ctrl,
            commands,
            intr,
            dcbaa,
            slots,
            inbox: Inbox::new(),
            next_token: 0,
        })
    }

    /// The controller.
    #[must_use]
    pub const fn controller(&self) -> &Controller<M> {
        &self.ctrl
    }

    /// Give everything back (to stop and reset the controller, or to
    /// build a new host after a controller reset): the running pieces and
    /// every slot's memory. Transfers in flight are forgotten.
    #[must_use]
    pub fn into_parts(self) -> HostParts<M, D, SLOTS, EPS> {
        HostParts {
            ctrl: self.ctrl,
            commands: self.commands,
            intr: self.intr,
            dcbaa: self.dcbaa,
            memory: self.slots.map(|s| SlotMemory {
                output: s.out.into_buffer(),
                input: s.input.into_buffer(),
                ep0_ring: s.ep0.into_buffer(),
                rings: s.rings.map(TransferRing::into_buffer),
            }),
        }
    }

    /// Apply what the interrupt handler's [`IrqHandle::take_irq`](crate::ctrl::IrqHandle::take_irq)
    /// returned (Linux `xhci_irq` -> `xhci_handle_events`): with events
    /// pending, route them as [`poll`](HostController::poll) does. A
    /// controller error or a vanished controller is the caller's to act on
    /// (halt and reset with the controller; drop the host).
    pub fn on_irq<B: Barrier>(&mut self, hal: &B, irq: crate::ctrl::Irq) -> Polled {
        match irq {
            crate::ctrl::Irq::Events => self.service(hal),
            _ => Polled::Idle,
        }
    }

    fn slot_index(&self, dev: DeviceHandle) -> Result<usize, TransferError> {
        find_slot(&self.slots, dev.0).ok_or(TransferError::Disconnected)
    }

    /// Drain interrupter 0 into the inbox.
    fn service<B: Barrier>(&mut self, hal: &B) -> Polled {
        let Self {
            intr, slots, inbox, ..
        } = self;
        let d = intr.drain_while(hal, |ev| route(slots, inbox, ev));
        if d.refused {
            Polled::Backpressure
        } else if d.taken > 0 {
            Polled::Progress
        } else {
            Polled::Idle
        }
    }

    /// Issue one command and wait for it (Linux `xhci_queue_*` +
    /// `wait_for_completion`), routing every other event meanwhile.
    async fn command<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cmd: Command,
    ) -> crate::Result<CommandCompletionEvent> {
        let Self {
            ctrl,
            commands,
            intr,
            slots,
            inbox,
            ..
        } = self;
        let mut events = || {
            if let Some(c) = inbox.pop_command() {
                return Some(c);
            }
            intr.drain_while(hal, |ev| route(slots, inbox, ev));
            inbox.pop_command()
        };
        let mut cx = CommandContext {
            hal,
            ring: commands,
            events: &mut events,
        };
        ctrl.command(&mut cx, cmd).await
    }

    /// Ring every stream (or the plain ring) of endpoint `e` that still
    /// has TDs queued.
    fn ring_pending<B: Barrier>(&self, hal: &B, i: usize, e: usize) {
        let s = &self.slots[i];
        let ep = s.eps[e];
        if ep.streams == 0 {
            if s.rings[e].in_flight() > 0 {
                self.ctrl.doorbells().ring(hal, s.id, ep.dci, 0);
            }
            return;
        }
        for st in 1..=ep.streams {
            if let Some(k) = ep.ring_for(e, st)
                && s.rings[k].in_flight() > 0
            {
                self.ctrl.doorbells().ring(hal, s.id, ep.dci, st);
            }
        }
    }

    /// Reset Endpoint + Set TR Dequeue Pointer on a halted endpoint (for
    /// the stream that halted), then ring it if TDs remain (Linux
    /// `xhci_handle_halted_endpoint` / `xhci_endpoint_reset` on a halted
    /// endpoint).
    async fn recover_halt<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        i: usize,
        ep: Option<usize>,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let s = &self.slots[i];
        let (slot, dci_, halted) = match ep {
            None => (s.id, 1, s.ep0_halted),
            Some(e) => (s.id, s.eps[e].dci, s.eps[e].halted),
        };
        let Some((dequeue, dcs, stream_id)) = halted else {
            return Ok(());
        };
        match self
            .command(
                hal,
                Command::ResetEndpoint {
                    slot_id: slot,
                    ep_id: dci_,
                    transfer_state_preserve: false,
                },
            )
            .await
        {
            Ok(_) | Err(crate::Error::Device(crate::error::Fault::Command(_))) => {}
            Err(e) => return Err(xerr(e, timeout)),
        }
        self.command(
            hal,
            Command::SetTrDequeuePointer {
                slot_id: slot,
                ep_id: dci_,
                stream_id,
                pointer: dequeue.0,
                dcs,
                sct: if stream_id == 0 {
                    0
                } else {
                    StreamContext::SCT_PRIMARY_RING
                },
            },
        )
        .await
        .map_err(|e| xerr(e, timeout))?;
        let s = &mut self.slots[i];
        match ep {
            None => {
                s.ep0_halted = None;
                if s.ep0.in_flight() > 0 {
                    self.ctrl.doorbells().ring(hal, slot, dci_, 0);
                }
            }
            Some(e) => {
                s.eps[e].halted = None;
                self.ring_pending(hal, i, e);
            }
        }
        Ok(())
    }

    /// Where the controller stopped on endpoint `ep` (`None`: EP0) for
    /// `stream_id`: the endpoint context's TR Dequeue Pointer, or the
    /// stream's from its Stream Context.
    fn hw_dequeue(&mut self, i: usize, ep: Option<usize>, stream_id: u16) -> BusAddr {
        let s = &mut self.slots[i];
        match ep {
            None => BusAddr(s.out.endpoint(1).dequeue_pointer),
            Some(e) if stream_id == 0 => BusAddr(s.out.endpoint(s.eps[e].dci).dequeue_pointer),
            Some(e) => {
                let arr = s.eps[e].array as usize;
                let off = usize::from(stream_id) * StreamContext::SIZE;
                let buf = s.rings[arr].buffer_mut();
                buf.sync_for_cpu(off, StreamContext::SIZE);
                let mut b = [0u8; StreamContext::SIZE];
                buf.read_bytes(off, &mut b);
                BusAddr(StreamContext::from_bytes(&b).dequeue)
            }
        }
    }

    /// The transfer ring of endpoint `ep` (`None`: EP0) for `stream_id`.
    fn ring_mut(
        &mut self,
        i: usize,
        ep: Option<usize>,
        stream_id: u16,
    ) -> Option<&mut TransferRing<D>> {
        let s = &mut self.slots[i];
        match ep {
            None => Some(&mut s.ep0),
            Some(e) => {
                let k = s.eps[e].ring_for(e, stream_id)?;
                Some(&mut s.rings[k])
            }
        }
    }

    /// Stop Endpoint; a Context State Error (already stopped or halted) is
    /// fine (Linux `xhci_handle_cmd_stop_ep`).
    async fn stop_endpoint<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        slot: u8,
        dci_: u8,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        match self
            .command(
                hal,
                Command::StopEndpoint {
                    slot_id: slot,
                    ep_id: dci_,
                    suspend: false,
                },
            )
            .await
        {
            Ok(_)
            | Err(crate::Error::Device(crate::error::Fault::Command(
                CompletionCode::ContextStateError,
            ))) => Ok(()),
            Err(e) => Err(xerr(e, timeout)),
        }
    }

    /// Remove TD `token` from a stopped endpoint's ring for `stream_id`
    /// (Linux `xhci_invalidate_cancelled_tds` for one TD): its TRBs become
    /// No Ops, or Set TR Dequeue Pointer moves the controller past it.
    /// `false` if the TD is not on that ring.
    async fn invalidate<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        i: usize,
        ep: Option<usize>,
        stream_id: u16,
        token: u32,
        timeout: Duration,
    ) -> Result<bool, TransferError> {
        let (slot, dci_) = {
            let s = &self.slots[i];
            (s.id, ep.map_or(1, |e| s.eps[e].dci))
        };
        let hw = self.hw_dequeue(i, ep, stream_id);
        let Some(ring) = self.ring_mut(i, ep, stream_id) else {
            return Ok(false);
        };
        match ring.cancel(hal, token, hw) {
            Some(CancelAction::SetDequeue { dequeue, dcs }) => {
                self.command(
                    hal,
                    Command::SetTrDequeuePointer {
                        slot_id: slot,
                        ep_id: dci_,
                        stream_id,
                        pointer: dequeue.0,
                        dcs,
                        sct: if stream_id == 0 {
                            0
                        } else {
                            StreamContext::SCT_PRIMARY_RING
                        },
                    },
                )
                .await
                .map_err(|e| xerr(e, timeout))?;
                Ok(true)
            }
            Some(CancelAction::NoOped) => Ok(true),
            None => Ok(false),
        }
    }

    /// Stop the endpoint and remove every TD on it, on every stream (Linux
    /// `xhci_urb_dequeue` → Stop Endpoint → `xhci_invalidate_cancelled_tds`
    /// → Set TR Dequeue, with the stream's ID and dequeue from its Stream
    /// Context).
    async fn cancel_all<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        i: usize,
        ep: Option<usize>,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let (slot, dci_, streams) = {
            let s = &self.slots[i];
            match ep {
                None => (s.id, 1, 0),
                Some(e) => (s.id, s.eps[e].dci, s.eps[e].streams),
            }
        };
        let in_flight = |s: &Slot<D, EPS>| -> usize {
            match ep {
                None => s.ep0.in_flight(),
                Some(e) => (0..=streams)
                    .filter_map(|st| s.eps[e].ring_for(e, st))
                    .map(|k| s.rings[k].in_flight())
                    .sum(),
            }
        };
        if in_flight(&self.slots[i]) > 0 {
            self.stop_endpoint(hal, slot, dci_, timeout).await?;
            for stream_id in 0..=streams {
                while let Some(token) = self.ring_mut(i, ep, stream_id).and_then(|r| r.oldest()) {
                    if !self
                        .invalidate(hal, i, ep, stream_id, token, timeout)
                        .await?
                    {
                        break;
                    }
                }
            }
        }
        let address = match ep {
            None => 0,
            Some(e) => self.slots[i].eps[e].address,
        };
        let dev = DeviceHandle(slot);
        while self
            .inbox
            .take(|c| c.device == dev && c.endpoint == address)
            .is_some()
        {}
        Ok(())
    }

    /// Drop every TD of endpoint `e` (its ring and its streams' rings).
    fn abandon_endpoint(s: &mut Slot<D, EPS>, e: usize) {
        let ep = s.eps[e];
        for st in 0..=ep.streams {
            if let Some(k) = ep.ring_for(e, st) {
                s.rings[k].abandon_all();
            }
        }
    }

    fn endpoint_index(&self, i: usize, endpoint: u8) -> Result<Option<usize>, TransferError> {
        if matches!(endpoint, 0 | 0x80) {
            return Ok(None);
        }
        self.slots[i]
            .eps
            .iter()
            .position(|e| e.address == endpoint && e.address != 0)
            .map(Some)
            .ok_or(TransferError::Host(0))
    }
}

impl<M: Mmio, D: DmaBuffer, const SLOTS: usize, const EPS: usize, const Q: usize> HostController
    for XhciHost<M, D, SLOTS, EPS, Q>
{
    fn root_ports(&self) -> u8 {
        self.ctrl.capabilities().max_ports()
    }

    fn root_port_is_usb3(&self, port: u8) -> bool {
        self.ctrl.port(port).is_usb3()
    }

    fn root_port_status(&self, port: u8) -> Option<(PortStatus, PortChange)> {
        let p = self.ctrl.port(port);
        let v = p.read();
        if v.0 == u32::MAX {
            return None;
        }
        Some(port_status_from_portsc(v, p.is_usb3(), p.speed()))
    }

    /// `xhci_hub_control` Set/ClearPortFeature. Selectors without an xHCI
    /// meaning here (indicator, U1/U2 timeouts, remote wake mask, test)
    /// are accepted and ignored.
    fn root_port_op(&mut self, port: u8, op: PortOp) -> Result<(), TransferError> {
        let p = self.ctrl.port(port);
        let v = p.read();
        if v.0 == u32::MAX {
            return Err(TransferError::ControllerGone);
        }
        let n = v.neutral();
        match op {
            PortOp::Set(port_feature::POWER) => p.set_power(true),
            PortOp::Clear(port_feature::POWER) => p.set_power(false),
            PortOp::Set(port_feature::RESET) => p.write(n.with(Portsc::PR, 1)),
            PortOp::Set(port_feature::BH_PORT_RESET) => {
                if p.is_usb3() {
                    p.write(n.with(Portsc::WPR, 1));
                }
            }
            PortOp::Set(port_feature::SUSPEND) => p.set_link_state(LinkState::U3),
            PortOp::LinkState(ls) => {
                p.set_link_state(LinkState::from_bits(((ls & link_state::MASK) >> 5) as u8));
            }
            PortOp::Clear(port_feature::ENABLE) => p.disable(),
            PortOp::Clear(f) => {
                let bit = match f {
                    port_feature::C_CONNECTION => Portsc::CSC.mask(),
                    port_feature::C_ENABLE => Portsc::PEC.mask(),
                    port_feature::C_OVER_CURRENT => Portsc::OCC.mask(),
                    port_feature::C_RESET => Portsc::PRC.mask(),
                    port_feature::C_BH_PORT_RESET => Portsc::WRC.mask(),
                    port_feature::C_LINK_STATE => Portsc::PLC.mask(),
                    port_feature::C_CONFIG_ERROR => Portsc::CEC.mask(),
                    _ => 0,
                };
                if bit != 0 {
                    p.clear_changes(bit);
                }
            }
            PortOp::Set(_) => {}
        }
        Ok(())
    }

    /// Enable Slot and the slot/EP0 contexts (`xhci_alloc_dev` +
    /// `xhci_setup_addressable_virt_dev`).
    async fn enable_device<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        topology: Topology,
        speed: Speed,
        timeout: Duration,
    ) -> Result<DeviceHandle, TransferError> {
        let Some(i) = self.slots.iter().position(|s| s.id == 0) else {
            return Err(TransferError::Host(
                CompletionCode::NoSlotsAvailableError.raw(),
            ));
        };
        let slot_type = self.ctrl.slot_type(topology.root_port);
        let ev = self
            .command(hal, Command::EnableSlot { slot_type })
            .await
            .map_err(|e| xerr(e, timeout))?;
        let id = ev.slot_id;
        if id == 0 || self.dcbaa.set(id, self.slots[i].out.bus_addr()).is_err() {
            return Err(TransferError::Host(0));
        }
        let xs = to_xspeed(speed);
        let tt = topology.tt.map(|(hub, port, multi)| (hub.0, port, multi));
        let s = &mut self.slots[i];
        s.id = id;
        s.speed = xs;
        s.out.clear();
        s.ep0.reset();
        s.ep0_halted = None;
        for r in &mut s.rings {
            r.reset();
        }
        s.eps = [Ep::default(); EPS];
        s.ep0_max_packet = speed.ep0_initial_max_packet();
        s.context = SlotContext::for_new_device(topology.route_string, xs, topology.root_port, tt);
        Ok(DeviceHandle(id))
    }

    /// Address Device with BSR (`xhci_setup_device(SETUP_CONTEXT_ONLY)`);
    /// a slot already in the Default state is left alone, as Linux does.
    async fn address_device_bsr<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        let s = &mut self.slots[i];
        if s.out.slot().slot_state == SlotState::Default {
            return Ok(());
        }
        let (deq, dcs) = s.ep0.dequeue_pointer();
        let ep0 = EndpointContext::for_ep0(s.ep0_max_packet, deq.0, dcs);
        s.input.prepare_address(&s.context, &ep0);
        let input = s.input.bus_addr();
        self.command(
            hal,
            Command::AddressDevice {
                input_context: input.0,
                slot_id: dev.0,
                bsr: true,
            },
        )
        .await
        .map(drop)
        .map_err(|e| xerr(e, timeout))
    }

    /// Address Device without BSR (`xhci_setup_device(SETUP_CONTEXT_ADDRESS)`),
    /// with EP0's dequeue taken from the ring's current position
    /// (`xhci_copy_ep0_dequeue_into_input_ctx`) and the SetAddress recovery
    /// interval after it.
    async fn address_device<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> Result<u8, TransferError> {
        let i = self.slot_index(dev)?;
        let s = &mut self.slots[i];
        let (deq, dcs) = s.ep0.dequeue_pointer();
        let ep0 = EndpointContext::for_ep0(s.ep0_max_packet, deq.0, dcs);
        s.input.prepare_address(&s.context, &ep0);
        let input = s.input.bus_addr();
        self.command(
            hal,
            Command::AddressDevice {
                input_context: input.0,
                slot_id: dev.0,
                bsr: false,
            },
        )
        .await
        .map_err(|e| xerr(e, timeout))?;
        hal.sleep(self.ctrl.timeouts().set_address_recovery).await;
        Ok(self.slots[i].out.slot().usb_device_address)
    }

    /// Evaluate Context for a new EP0 max packet (`xhci_check_ep0_maxpacket`).
    async fn set_ep0_max_packet<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        max_packet: u16,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        let s = &mut self.slots[i];
        s.ep0_max_packet = max_packet;
        let state = s.out.slot().slot_state;
        if state == SlotState::DisabledEnabled {
            // Not addressed yet: the next Address Device carries it.
            return Ok(());
        }
        let cur = s.out.endpoint(1);
        s.input.prepare_ep0_max_packet(&cur, max_packet);
        let input = s.input.bus_addr();
        self.command(
            hal,
            Command::EvaluateContext {
                input_context: input.0,
                slot_id: dev.0,
            },
        )
        .await
        .map(drop)
        .map_err(|e| xerr(e, timeout))
    }

    /// One control transfer on EP0 (`xhci_queue_ctrl_tx` + the URB's
    /// completion). A stall resets EP0 before returning (Linux recovers a
    /// halted default endpoint itself); a timeout cancels the TD.
    async fn control<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        setup: SetupPacket,
        data: Option<Segment>,
        timeout: Duration,
    ) -> Result<u32, TransferError> {
        let i = self.slot_index(dev)?;
        self.next_token = self.next_token.wrapping_add(1);
        let token = self.next_token;
        let req = ControlRequest {
            setup: xusb::SetupPacket::from_bytes(&setup.to_bytes()),
            buffer: data.map_or(BusAddr(0), |s| s.addr),
            token,
            interrupter: 0,
        };
        let superspeed = self.slots[i].speed.is_superspeed();
        self.slots[i]
            .ep0
            .queue_control(hal, &req, superspeed)
            .map_err(|e| xerr(e, timeout))?;
        self.ctrl.doorbells().ring(hal, dev.0, 1, 0);
        let poll = self.ctrl.timeouts().event_poll;
        let bound = hw::Bound::new(timeout, poll);
        let r = hw::wait::until(hal, crate::error::Wait::ControlTransfer, bound, || {
            if let Some(c) = self
                .inbox
                .take(|c| c.device == dev && c.endpoint == 0 && c.token == token)
            {
                return Some(c);
            }
            self.service(hal);
            self.inbox
                .take(|c| c.device == dev && c.endpoint == 0 && c.token == token)
        })
        .await;
        if let Ok(c) = r {
            if self.slots[i].ep0_halted.is_some() {
                self.recover_halt(hal, i, None, timeout).await?;
            }
            c.status.map(|()| c.transferred)
        } else {
            self.cancel_all(hal, i, None, timeout).await?;
            Err(TransferError::Timeout(Timeout::new(timeout)))
        }
    }

    /// Configure Endpoint with every current endpoint dropped and
    /// `endpoints` added (`xhci_check_bandwidth` over the core's drop/add
    /// lists, `xhci_endpoint_init` for each context).
    async fn configure_endpoints<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoints: &[EndpointInfo],
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        if endpoints.len() > EPS {
            return Err(TransferError::Host(CompletionCode::ResourceError.raw()));
        }
        let host = HostInfo {
            hci_version: self.ctrl.hci_version(),
            lec: self.ctrl.hci_version() >= 0x110
                && self
                    .ctrl
                    .capabilities()
                    .hccparams2
                    .is_set(crate::regs::Hccparams2::LEC),
            limits: self.ctrl.quirks().interval_limits(),
        };
        let s = &mut self.slots[i];
        let mut drop_flags = 0u32;
        for e in s.eps.iter().filter(|e| e.address != 0) {
            drop_flags |= 1 << e.dci;
        }
        if drop_flags == 0 && endpoints.is_empty() {
            return Ok(());
        }
        let mut add = [(0u8, EndpointContext::default()); EPS];
        let mut eps = [Ep::default(); EPS];
        for (k, info) in endpoints.iter().enumerate() {
            let d = info.desc;
            let xd = xusb::EndpointDescriptor {
                address: d.address,
                attributes: d.attributes,
                max_packet_size: d.max_packet_size,
                interval: d.interval,
            };
            let comp = info.companion.map(|c| xusb::SsEndpointCompanion {
                max_burst: c.max_burst,
                attributes: c.attributes,
                bytes_per_interval: c.bytes_per_interval,
            });
            s.rings[k].reset();
            let (deq, dcs) = s.rings[k].dequeue_pointer();
            let ctx =
                EndpointContext::from_descriptor(&xd, comp.as_ref(), s.speed, host, deq.0, dcs);
            let n = dci(d.address & 0x0f, d.address & 0x80 != 0);
            add[k] = (n, ctx);
            eps[k] = Ep {
                address: d.address,
                dci: n,
                max_packet: ctx.max_packet_size,
                halted: None,
                isoch: d.attributes & 3 == 1,
                max_burst: ctx.max_burst_size,
                // Bulk companions: MaxStreams in bmAttributes 4:0 (USB 3.2 9.6.7).
                max_streams_exp: if d.attributes & 3 == 2 {
                    info.companion.map_or(0, |c| c.attributes & 0x1f)
                } else {
                    0
                },
                streams: 0,
                array: 0,
                first_stream: 0,
            };
        }
        s.input.clear_endpoints();
        let slot = s.out.slot();
        s.input
            .prepare_configure(&slot, &add[..endpoints.len()], drop_flags);
        let input = s.input.bus_addr();
        // The old endpoints are gone either way; forget their TDs.
        for e in 0..EPS {
            if s.eps[e].address != 0 {
                Self::abandon_endpoint(s, e);
            }
        }
        s.eps = [Ep::default(); EPS];
        self.command(
            hal,
            Command::ConfigureEndpoint {
                input_context: input.0,
                slot_id: dev.0,
                deconfigure: false,
            },
        )
        .await
        .map_err(|e| xerr(e, timeout))?;
        self.slots[i].eps = eps;
        Ok(())
    }

    /// `xhci_update_hub_device`: Hub, Number of Ports, MTT and TT Think
    /// Time in the slot context, through Configure Endpoint (1.0+ hosts;
    /// Evaluate Context on 0.95).
    async fn update_hub_device<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        info: HubInfo,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        let hci = self.ctrl.hci_version();
        let s = &mut self.slots[i];
        let mut slot = s.out.slot();
        slot.hub = true;
        slot.mtt = info.multi_tt && s.speed == XSpeed::High;
        if hci > 0x95 {
            slot.num_ports = info.num_ports;
            if hci < 0x100 || s.speed == XSpeed::High {
                // ns to FS bit times, in units of 8 (TT_THINK_TIME).
                slot.ttt = ((info.tt_think_time_ns / 666).saturating_sub(1) as u8).min(3);
            }
        }
        s.input.clear_endpoints();
        s.input.prepare_configure(&slot, &[], 0);
        let input = s.input.bus_addr();
        let cmd = if hci > 0x95 {
            Command::ConfigureEndpoint {
                input_context: input.0,
                slot_id: dev.0,
                deconfigure: false,
            }
        } else {
            Command::EvaluateContext {
                input_context: input.0,
                slot_id: dev.0,
            }
        };
        self.command(hal, cmd)
            .await
            .map(drop)
            .map_err(|e| xerr(e, timeout))
    }

    /// Reset Device (`xhci_discover_or_reset_device`): the slot returns to
    /// Default with only EP0; every other endpoint's TDs are dropped.
    async fn reset_device<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        match self
            .command(hal, Command::ResetDevice { slot_id: dev.0 })
            .await
        {
            // Already in Default: nothing to reset.
            Ok(_)
            | Err(crate::Error::Device(crate::error::Fault::Command(
                CompletionCode::ContextStateError,
            ))) => {}
            Err(e) => return Err(xerr(e, timeout)),
        }
        let s = &mut self.slots[i];
        for e in 0..EPS {
            if s.eps[e].address != 0 {
                Self::abandon_endpoint(s, e);
            }
        }
        s.eps = [Ep::default(); EPS];
        s.ep0.abandon_all();
        s.ep0_halted = None;
        while self.inbox.take(|c| c.device == dev).is_some() {}
        Ok(())
    }

    /// Disable Slot and release the slot's memory (`xhci_free_dev`).
    async fn disable_device<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        let r = self
            .command(hal, Command::DisableSlot { slot_id: dev.0 })
            .await;
        let _ = self.dcbaa.clear(dev.0);
        let s = &mut self.slots[i];
        s.id = 0;
        s.eps = [Ep::default(); EPS];
        while self.inbox.take(|c| c.device == dev).is_some() {}
        r.map(drop).map_err(|e| xerr(e, timeout))
    }

    /// The host half of clearing a halt (`xhci_endpoint_reset`): Reset
    /// Endpoint and Set TR Dequeue Pointer if the endpoint halted.
    async fn reset_endpoint<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        let e = self.endpoint_index(i, endpoint)?;
        self.recover_halt(hal, i, e, timeout).await
    }

    /// Queue a bulk or interrupt TD and ring the endpoint
    /// (`xhci_queue_bulk_tx` / `xhci_queue_intr_tx`). A halted endpoint
    /// refuses with `Stall` until its halt is cleared.
    fn submit<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        let Some(e) = self.endpoint_index(i, xfer.endpoint)? else {
            return Err(TransferError::Host(0));
        };
        let s = &mut self.slots[i];
        let ep = s.eps[e];
        if ep.halted.is_some() {
            return Err(TransferError::Stall);
        }
        if ep.streams > 0 || ep.isoch {
            // Streams need a stream ID; isochronous packets their own call.
            return Err(TransferError::Unsupported);
        }
        let req = BulkRequest {
            buffer: xfer.data.addr,
            len: xfer.data.len,
            dir_in: xfer.endpoint & 0x80 != 0,
            max_packet: ep.max_packet,
            token: xfer.token,
            event_data: None,
            zero_packet: xfer.needs_zero_packet(ep.max_packet),
            interrupter: 0,
        };
        s.rings[e]
            .queue_bulk(hal, &req)
            .map_err(|e| xerr(e, Duration::ZERO))?;
        self.ctrl.doorbells().ring(hal, dev.0, ep.dci, 0);
        Ok(())
    }

    fn poll<B: Barrier>(&mut self, hal: &B) -> Polled {
        self.service(hal)
    }

    fn take_completion(&mut self, dev: DeviceHandle, endpoint: u8) -> Option<Completion> {
        self.inbox
            .take(|c| c.device == dev && c.endpoint == endpoint)
    }

    fn take_any_completion(&mut self) -> Option<Completion> {
        self.inbox.take(|_| true)
    }

    async fn cancel<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        let e = self.endpoint_index(i, endpoint)?;
        self.cancel_all(hal, i, e, timeout).await
    }

    /// `usb_unlink_urb` on one URB (Linux `xhci_urb_dequeue` for one TD):
    /// Stop Endpoint, the TD's TRBs become No Ops (or Set TR Dequeue moves
    /// past it), then the endpoint's other TDs are rung again unless the
    /// endpoint is halted, which stays the owner's to clear.
    async fn cancel_transfer<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        token: u32,
        timeout: Duration,
    ) -> Result<bool, TransferError> {
        let i = self.slot_index(dev)?;
        let e = self.endpoint_index(i, endpoint)?;
        let streams = e.map_or(0, |e| self.slots[i].eps[e].streams);
        let Some(stream_id) =
            (0..=streams).find(|&st| self.ring_mut(i, e, st).is_some_and(|r| r.has_token(token)))
        else {
            return Ok(false);
        };
        let (slot, dci_) = {
            let s = &self.slots[i];
            (s.id, e.map_or(1, |e| s.eps[e].dci))
        };
        self.stop_endpoint(hal, slot, dci_, timeout).await?;
        // The TD may have completed while the endpoint was stopping: its
        // event is routed by the Stop Endpoint wait, and then it is not
        // cancelled.
        let cancelled = self
            .invalidate(hal, i, e, stream_id, token, timeout)
            .await?;
        let halted = match e {
            None => self.slots[i].ep0_halted.is_some(),
            Some(e) => self.slots[i].eps[e].halted.is_some(),
        };
        if !halted {
            match e {
                None => {
                    if self.slots[i].ep0.in_flight() > 0 {
                        self.ctrl.doorbells().ring(hal, slot, 1, 0);
                    }
                }
                Some(e) => self.ring_pending(hal, i, e),
            }
        }
        Ok(cancelled)
    }

    fn take_port_changes(&mut self) -> u64 {
        core::mem::take(&mut self.inbox.port_changes)
    }

    /// `xhci_alloc_streams`: size the stream set ([`stream_sizing`] over
    /// the request, the companions and HCCPARAMS1.MaxPSASize), give each
    /// endpoint a Stream Context Array and a ring per stream, then
    /// Configure Endpoint with the endpoints dropped and re-added carrying
    /// MaxPStreams, LSA and the array's address
    /// (`xhci_setup_streams_ep_input_ctx`).
    ///
    /// Memory comes from the device's spare [`SlotMemory`] rings (those no
    /// configured endpoint uses): one per endpoint for the array, one per
    /// stream per endpoint. The stream count is limited to what they hold.
    async fn alloc_streams<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoints: &[u8],
        streams: u16,
        timeout: Duration,
    ) -> Result<u16, TransferError> {
        let i = self.slot_index(dev)?;
        let host_entries = self.ctrl.capabilities().max_psa_size();
        // MaxPSASize 0 (2 entries) means no streams; and the quirk.
        if self.ctrl.quirks().contains(XQuirks::BROKEN_STREAMS) || host_entries < 4 {
            return Err(TransferError::Unsupported);
        }
        if endpoints.is_empty() || endpoints.len() > EPS {
            return Err(TransferError::Host(0));
        }
        let mut idx = [0usize; EPS];
        let mut companion_max = u32::MAX;
        for (n, &addr) in endpoints.iter().enumerate() {
            let Some(e) = self.endpoint_index(i, addr)? else {
                return Err(TransferError::Host(0));
            };
            let ep = self.slots[i].eps[e];
            // xhci_check_streams_endpoint.
            if ep.max_streams_exp == 0 || ep.streams > 0 || self.slots[i].rings[e].in_flight() > 0 {
                return Err(TransferError::Unsupported);
            }
            if idx[..n].contains(&e) {
                return Err(TransferError::Host(0));
            }
            idx[n] = e;
            companion_max = companion_max.min(1u32 << ep.max_streams_exp.min(16));
        }
        let idx = &idx[..endpoints.len()];
        // Spare ring slots, in order.
        let s = &self.slots[i];
        let mut spare = [0usize; EPS];
        let mut nspare = 0;
        for k in 0..EPS {
            if !(0..EPS).any(|e| s.eps[e].uses(e, k)) {
                spare[nspare] = k;
                nspare += 1;
            }
        }
        let per_ep = nspare / endpoints.len();
        if per_ep < 2 {
            return Err(TransferError::Host(CompletionCode::ResourceError.raw()));
        }
        // An array must fit one ring buffer.
        let array_bytes = s.rings[spare[0]].ring().buffer().len();
        let fit = (array_bytes / StreamContext::SIZE).saturating_sub(1);
        let want = streams
            .min((per_ep - 1).min(usize::from(u16::MAX)) as u16)
            .min(fit.min(usize::from(u16::MAX)) as u16);
        let Some(size) = stream_sizing(want, companion_max, host_entries) else {
            return Err(TransferError::Unsupported);
        };
        if size.entries as usize * StreamContext::SIZE > array_bytes {
            return Err(TransferError::Host(CompletionCode::ResourceError.raw()));
        }
        // Lay out: per endpoint, one array slot then `streams` ring slots.
        let stride = 1 + usize::from(size.streams);
        let mut mask = 0u32;
        let mut add = [(0u8, EndpointContext::default()); EPS];
        let s = &mut self.slots[i];
        for (n, &e) in idx.iter().enumerate() {
            let base = n * stride;
            let array = spare[base];
            for st in 0..size.streams as usize {
                s.rings[spare[base + 1 + st]].reset();
            }
            // Stream rings must be contiguous slots for `ring_for`: use the
            // spare list only if it is; otherwise give up cleanly.
            let first = spare[base + 1];
            if spare[base + usize::from(size.streams)] != first + usize::from(size.streams) - 1 {
                return Err(TransferError::Host(CompletionCode::ResourceError.raw()));
            }
            // The Stream Context Array: entry 0 reserved, then each ring.
            let len = size.entries as usize * StreamContext::SIZE;
            for slot in 0..size.entries as usize {
                let entry = if slot == 0 || slot > usize::from(size.streams) {
                    StreamContext::default()
                } else {
                    let (deq, dcs) = s.rings[first + slot - 1].dequeue_pointer();
                    StreamContext::primary_ring(deq.0, dcs)
                };
                s.rings[array]
                    .buffer_mut()
                    .write_bytes(slot * StreamContext::SIZE, &entry.to_bytes());
            }
            let addr = s.rings[array].ring().buffer().bus_addr();
            s.rings[array].buffer_mut().sync_for_device(0, len);
            let dci_ = s.eps[e].dci;
            let mut ctx = s.out.endpoint(dci_);
            ctx.max_pstreams = size.max_pstreams;
            ctx.lsa = true;
            ctx.dequeue_pointer = addr.0;
            ctx.dcs = false;
            add[n] = (dci_, ctx);
            mask |= 1 << dci_;
            s.eps[e].array = array as u8;
            s.eps[e].first_stream = first as u8;
        }
        s.input.clear_endpoints();
        let slot = s.out.slot();
        s.input.prepare_configure(&slot, &add[..idx.len()], mask);
        let input = s.input.bus_addr();
        self.command(
            hal,
            Command::ConfigureEndpoint {
                input_context: input.0,
                slot_id: dev.0,
                deconfigure: false,
            },
        )
        .await
        .map_err(|e| xerr(e, timeout))?;
        for &e in idx {
            self.slots[i].eps[e].streams = size.streams;
        }
        Ok(size.streams)
    }

    /// `xhci_free_streams`: Configure Endpoint with each endpoint back on
    /// its own ring (`xhci_setup_no_streams_ep_input_ctx`); the stream
    /// rings and arrays return to the spare pool.
    async fn free_streams<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoints: &[u8],
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        let mut mask = 0u32;
        let mut add = [(0u8, EndpointContext::default()); EPS];
        let mut n = 0;
        for &addr in endpoints {
            let Some(e) = self.endpoint_index(i, addr)? else {
                return Err(TransferError::Host(0));
            };
            let s = &mut self.slots[i];
            if s.eps[e].streams == 0 || n >= EPS {
                continue;
            }
            Self::abandon_endpoint(s, e);
            s.rings[e].reset();
            let (deq, dcs) = s.rings[e].dequeue_pointer();
            let dci_ = s.eps[e].dci;
            let mut ctx = s.out.endpoint(dci_);
            ctx.max_pstreams = 0;
            ctx.lsa = false;
            ctx.dequeue_pointer = deq.0;
            ctx.dcs = dcs;
            add[n] = (dci_, ctx);
            n += 1;
            mask |= 1 << dci_;
        }
        if n == 0 {
            return Ok(());
        }
        let s = &mut self.slots[i];
        s.input.clear_endpoints();
        let slot = s.out.slot();
        s.input.prepare_configure(&slot, &add[..n], mask);
        let input = s.input.bus_addr();
        let r = self
            .command(
                hal,
                Command::ConfigureEndpoint {
                    input_context: input.0,
                    slot_id: dev.0,
                    deconfigure: false,
                },
            )
            .await
            .map(drop)
            .map_err(|e| xerr(e, timeout));
        for &addr in endpoints {
            if let Ok(Some(e)) = self.endpoint_index(i, addr) {
                let s = &mut self.slots[i];
                let ep = s.eps[e];
                if ep.streams > 0 {
                    s.rings[ep.array as usize].reset();
                    s.eps[e].streams = 0;
                }
            }
        }
        r
    }

    /// Queue a bulk TD on stream `stream` and ring the endpoint with that
    /// stream ID (`xhci_queue_bulk_tx` with `urb->stream_id`).
    fn submit_stream<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
        stream: u16,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        let Some(e) = self.endpoint_index(i, xfer.endpoint)? else {
            return Err(TransferError::Host(0));
        };
        let s = &mut self.slots[i];
        let ep = s.eps[e];
        if ep.halted.is_some() {
            return Err(TransferError::Stall);
        }
        let (Some(k), true) = (ep.ring_for(e, stream), ep.streams > 0) else {
            return Err(TransferError::Unsupported);
        };
        let req = BulkRequest {
            buffer: xfer.data.addr,
            len: xfer.data.len,
            dir_in: xfer.endpoint & 0x80 != 0,
            max_packet: ep.max_packet,
            token: xfer.token,
            event_data: None,
            zero_packet: xfer.needs_zero_packet(ep.max_packet),
            interrupter: 0,
        };
        s.rings[k]
            .queue_bulk(hal, &req)
            .map_err(|e| xerr(e, Duration::ZERO))?;
        self.ctrl.doorbells().ring(hal, dev.0, ep.dci, stream);
        Ok(())
    }

    /// Queue one isochronous TD (`xhci_queue_isoc_tx` for one frame
    /// descriptor) and ring the endpoint. A frame number is used only when
    /// the host has HCCPARAMS1.CFC; otherwise the TD starts ASAP, as Linux
    /// does.
    fn submit_isoch<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
        start: IsochStart,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        let Some(e) = self.endpoint_index(i, xfer.endpoint)? else {
            return Err(TransferError::Host(0));
        };
        let cfc = self
            .ctrl
            .capabilities()
            .hccparams1
            .is_set(crate::regs::Hccparams1::CFC);
        let s = &mut self.slots[i];
        let ep = s.eps[e];
        if !ep.isoch {
            return Err(TransferError::Unsupported);
        }
        let superspeed = matches!(s.speed, XSpeed::Super | XSpeed::SuperPlus);
        let req = IsochRequest {
            buffer: xfer.data.addr,
            len: xfer.data.len,
            dir_in: xfer.endpoint & 0x80 != 0,
            max_packet: ep.max_packet & 0x7ff,
            max_burst: if superspeed { ep.max_burst } else { 0 },
            superspeed,
            frame: match start {
                IsochStart::Frame(f) if cfc => Some(f & 0x7ff),
                _ => None,
            },
            token: xfer.token,
            interrupter: 0,
        };
        s.rings[e]
            .queue_isoch(hal, &req)
            .map_err(|e| xerr(e, Duration::ZERO))?;
        self.ctrl.doorbells().ring(hal, dev.0, ep.dci, 0);
        Ok(())
    }

    /// MFINDEX in frames (`xhci_get_frame`: `readl(&xhci->run_regs->microframe_index) >> 3`).
    fn frame_number(&self) -> Option<u16> {
        let v = self.ctrl.rt().read(crate::regs::MFINDEX);
        if v == u32::MAX {
            return None;
        }
        Some(((v & 0x3fff) >> 3) as u16)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn portsc_maps_like_xhci_get_port_status() {
        // USB 2 port, HS device connected, enabled, powered, CSC + PRC.
        let v = Portsc(0)
            .with(Portsc::CCS, 1)
            .with(Portsc::PED, 1)
            .with(Portsc::PP, 1)
            .with(Portsc::CSC, 1)
            .with(Portsc::PRC, 1);
        let (s, c) = port_status_from_portsc(v, false, XSpeed::High);
        assert_eq!(
            s.0,
            PortStatus::CONNECTION
                | PortStatus::ENABLE
                | PortStatus::POWER
                | PortStatus::HIGH_SPEED
        );
        assert_eq!(c.0, PortChange::CONNECTION | PortChange::RESET);
        // USB 3 port in SS.Inactive with WRC: link state and BH change.
        let v = Portsc(0)
            .with(Portsc::PP, 1)
            .with(Portsc::PLS, 6)
            .with(Portsc::WRC, 1)
            .with(Portsc::PLC, 1);
        let (s, c) = port_status_from_portsc(v, true, XSpeed::Undefined);
        assert_eq!(s.link_state(), link_state::SS_INACTIVE);
        assert!(s.powered(true));
        assert!(s.warm_reset_required(true));
        assert_eq!(c.0, PortChange::BH_RESET | PortChange::LINK_STATE);
        // CAS forces Compliance and a connection.
        let v = Portsc(0).with(Portsc::CAS, 1).with(Portsc::PLS, 5);
        let (s, _) = port_status_from_portsc(v, true, XSpeed::Undefined);
        assert!(s.connected());
        assert_eq!(s.link_state(), link_state::COMP_MOD);
        // Resume reads as U3.
        let v = Portsc(0).with(Portsc::PLS, 15);
        assert_eq!(
            port_status_from_portsc(v, true, XSpeed::Undefined)
                .0
                .link_state(),
            link_state::U3
        );
        // USB 2 suspend.
        let v = Portsc(0).with(Portsc::PP, 1).with(Portsc::PLS, 3);
        assert!(port_status_from_portsc(v, false, XSpeed::Full).0.0 & PortStatus::SUSPEND != 0);
    }

    #[test]
    fn completion_codes() {
        assert_eq!(status_of(CompletionCode::ShortPacket), Ok(()));
        assert_eq!(
            status_of(CompletionCode::StallError),
            Err(TransferError::Stall)
        );
        assert_eq!(
            status_of(CompletionCode::BabbleDetectedError),
            Err(TransferError::Babble)
        );
        assert_eq!(
            status_of(CompletionCode::UsbTransactionError),
            Err(TransferError::TransactionError)
        );
    }
}
