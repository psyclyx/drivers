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
//! context: transfer rings are built with `NO_SOFT_RETRY`, so a USB
//! Transaction Error halts the endpoint and is reported (Linux retries it
//! with a soft Reset Endpoint from the event handler); a halted bulk or
//! interrupt endpoint is reset when the core clears the halt
//! ([`reset_endpoint`](HostController::reset_endpoint)), a halted EP0 at
//! the end of the failed control transfer; [`reset_endpoint`](HostController::reset_endpoint)
//! on an endpoint that is not halted does nothing (Linux drops and re-adds
//! it to reset the data toggle). Command waits use the controller's own
//! `Timeouts::command` bound; control transfers use the core's.

use core::time::Duration;

use pure_hw::{BusAddr, DmaBuffer, Hal, Mmio, Segment, Timeout};
use pure_xhci::ctrl::{CommandContext, CommandRing, Controller};
use pure_xhci::mem::{Dcbaa, DeviceContext, InputContext};
use pure_xhci::quirks::Quirks as XQuirks;
use pure_xhci::regs::{LinkState, Portsc, Speed as XSpeed};
use pure_xhci::wire::context::HostInfo;
use pure_xhci::wire::usb as xusb;
use pure_xhci::wire::{
    Command, CommandCompletionEvent, CompletionCode, EndpointContext, Event, SlotContext,
    SlotState, TransferEvent, dci,
};
use pure_xhci::xfer::{
    BulkRequest, CancelAction, Completion as XCompletion, ControlRequest, Interrupter, Recovery,
    TransferRing,
};

use crate::host::{
    Completion, DeviceHandle, EndpointInfo, HostController, HubInfo, PortOp, Topology, Transfer,
    TransferError,
};
use crate::wire::ch9::{SetupPacket, Speed};
use crate::wire::hub::{PortChange, PortStatus, link_state, port_feature};

/// Completions the host holds before the caller takes them.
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

/// A configured non-control endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Ep {
    /// Endpoint address; 0 = unused.
    address: u8,
    dci: u8,
    max_packet: u16,
    /// Halted with this TR Dequeue to restore (`Recovery::ResetEndpoint`).
    halted: Option<(BusAddr, bool)>,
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
    ep0_halted: Option<(BusAddr, bool)>,
    rings: [TransferRing<D>; EPS],
    eps: [Ep; EPS],
}

/// Where events go between the interrupter and their waiters.
#[derive(Debug)]
struct Inbox {
    queue: [Option<Completion>; COMPLETION_QUEUE],
    queued: usize,
    /// Completions dropped because the queue was full.
    dropped: u32,
    commands: [Option<CommandCompletionEvent>; MAILBOX],
    port_changes: u64,
}

impl Inbox {
    fn push(&mut self, c: Completion) {
        if self.queued == COMPLETION_QUEUE {
            self.dropped += 1;
            return;
        }
        self.queue[self.queued] = Some(c);
        self.queued += 1;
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
    fn push_command(&mut self, c: CommandCompletionEvent) {
        if let Some(s) = self.commands.iter_mut().find(|s| s.is_none()) {
            *s = Some(c);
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
pub struct XhciHost<M: Mmio, D: DmaBuffer, const SLOTS: usize, const EPS: usize> {
    ctrl: Controller<M>,
    commands: CommandRing<D>,
    intr: Interrupter<M, D>,
    dcbaa: Dcbaa<D>,
    slots: [Slot<D, EPS>; SLOTS],
    inbox: Inbox,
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

fn xerr(e: pure_xhci::Error, timeout: Duration) -> TransferError {
    use pure_xhci::Error as E;
    match e {
        E::ControllerGone => TransferError::ControllerGone,
        E::Timeout { timeout, .. } => TransferError::Timeout(timeout),
        E::CommandAborted | E::CommandRingStuck => {
            TransferError::Timeout(Timeout { after: timeout })
        }
        E::RingFull => TransferError::Busy,
        E::Command(code) => match status_of(code) {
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

/// Route one event (Linux `xhci_handle_event`).
fn route<D: DmaBuffer, const EPS: usize>(slots: &mut [Slot<D, EPS>], inbox: &mut Inbox, ev: Event) {
    match ev {
        Event::Transfer(t) => route_transfer(slots, inbox, &t),
        Event::CommandCompletion(c) => inbox.push_command(c),
        Event::PortStatusChange { port_id, .. } if port_id < 64 => {
            inbox.port_changes |= 1 << port_id;
        }
        _ => {}
    }
}

fn route_transfer<D: DmaBuffer, const EPS: usize>(
    slots: &mut [Slot<D, EPS>],
    inbox: &mut Inbox,
    t: &TransferEvent,
) {
    let Some(i) = find_slot(slots, t.slot_id) else {
        return;
    };
    let s = &mut slots[i];
    let (address, ring, halted) = if t.ep_id == 1 {
        (0, &mut s.ep0, &mut s.ep0_halted)
    } else {
        let Some(e) = s
            .eps
            .iter()
            .position(|e| e.address != 0 && e.dci == t.ep_id)
        else {
            return;
        };
        (s.eps[e].address, &mut s.rings[e], &mut s.eps[e].halted)
    };
    if let XCompletion::Done(d) = ring.complete(t) {
        if let Recovery::ResetEndpoint { dequeue, dcs } = d.recovery {
            *halted = Some((dequeue, dcs));
        }
        inbox.push(Completion {
            device: DeviceHandle(s.id),
            endpoint: address,
            token: d.token,
            transferred: d.transferred,
            status: status_of(d.code),
        });
    }
}

impl<M: Mmio, D: DmaBuffer, const SLOTS: usize, const EPS: usize> XhciHost<M, D, SLOTS, EPS> {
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
    ) -> pure_xhci::Result<Self> {
        let csz = ctrl.context_size();
        let quirks = ctrl.quirks().with(XQuirks::NO_SOFT_RETRY);
        let hci = ctrl.hci_version();
        let slots = memory.map(|m| -> pure_xhci::Result<Slot<D, EPS>> {
            let mut err = None;
            let rings = m.rings.map(|b| {
                TransferRing::new(b, trbs_per_segment, quirks, hci).map_err(|e| {
                    err = Some(e);
                })
            });
            if let Some(e) = err {
                return Err(e);
            }
            // Every entry is Ok here.
            let rings = rings.map(Result::ok);
            if rings.iter().any(Option::is_none) {
                return Err(pure_xhci::Error::Protocol);
            }
            Ok(Slot {
                id: 0,
                speed: XSpeed::Undefined,
                context: SlotContext::default(),
                ep0_max_packet: 8,
                out: DeviceContext::new(m.output, csz)?,
                input: InputContext::new(m.input, csz)?,
                ep0: TransferRing::new(m.ep0_ring, trbs_per_segment, quirks, hci)?,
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
            inbox: Inbox {
                queue: [None; COMPLETION_QUEUE],
                queued: 0,
                dropped: 0,
                commands: [None; MAILBOX],
                port_changes: 0,
            },
            next_token: 0,
        })
    }

    /// The controller.
    #[must_use]
    pub const fn controller(&self) -> &Controller<M> {
        &self.ctrl
    }

    /// Completions dropped because the queue was full (the caller did not
    /// take them fast enough).
    #[must_use]
    pub const fn dropped_completions(&self) -> u32 {
        self.inbox.dropped
    }

    /// Give everything back (to stop and reset the controller).
    pub fn into_parts(self) -> (Controller<M>, CommandRing<D>, Interrupter<M, D>, Dcbaa<D>) {
        (self.ctrl, self.commands, self.intr, self.dcbaa)
    }

    fn slot_index(&self, dev: DeviceHandle) -> Result<usize, TransferError> {
        find_slot(&self.slots, dev.0).ok_or(TransferError::Disconnected)
    }

    /// Drain interrupter 0 into the inbox.
    fn service<H: Hal>(&mut self, hal: &H) -> bool {
        let Self {
            intr, slots, inbox, ..
        } = self;
        let mut any = false;
        for ev in intr.events(hal) {
            any = true;
            route(slots, inbox, ev);
        }
        any
    }

    /// Issue one command and wait for it (Linux `xhci_queue_*` +
    /// `wait_for_completion`), routing every other event meanwhile.
    async fn command<H: Hal>(
        &mut self,
        hal: &H,
        cmd: Command,
    ) -> pure_xhci::Result<CommandCompletionEvent> {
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
            for ev in intr.events(hal) {
                route(slots, inbox, ev);
            }
            inbox.pop_command()
        };
        let mut cx = CommandContext {
            hal,
            ring: commands,
            events: &mut events,
        };
        ctrl.command(&mut cx, cmd).await
    }

    /// Reset Endpoint + Set TR Dequeue Pointer on a halted endpoint, then
    /// ring it if TDs remain (Linux `xhci_handle_halted_endpoint` /
    /// `xhci_endpoint_reset` on a halted endpoint).
    async fn recover_halt<H: Hal>(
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
        let Some((dequeue, dcs)) = halted else {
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
            Ok(_) | Err(pure_xhci::Error::Command(_)) => {}
            Err(e) => return Err(xerr(e, timeout)),
        }
        self.command(
            hal,
            Command::SetTrDequeuePointer {
                slot_id: slot,
                ep_id: dci_,
                stream_id: 0,
                pointer: dequeue.0,
                dcs,
                sct: 0,
            },
        )
        .await
        .map_err(|e| xerr(e, timeout))?;
        let s = &mut self.slots[i];
        let pending = match ep {
            None => {
                s.ep0_halted = None;
                s.ep0.in_flight()
            }
            Some(e) => {
                s.eps[e].halted = None;
                s.rings[e].in_flight()
            }
        };
        if pending > 0 {
            self.ctrl.doorbells().ring(hal, slot, dci_, 0);
        }
        Ok(())
    }

    /// Stop the endpoint and remove every TD on it (Linux `xhci_urb_dequeue`
    /// → Stop Endpoint → `xhci_invalidate_cancelled_tds` → Set TR Dequeue).
    async fn cancel_all<H: Hal>(
        &mut self,
        hal: &H,
        i: usize,
        ep: Option<usize>,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let (slot, dci_, in_flight) = {
            let s = &self.slots[i];
            match ep {
                None => (s.id, 1, s.ep0.in_flight()),
                Some(e) => (s.id, s.eps[e].dci, s.rings[e].in_flight()),
            }
        };
        if in_flight > 0 {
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
                // Context State Error: already stopped or halted.
                Ok(_) | Err(pure_xhci::Error::Command(CompletionCode::ContextStateError)) => {}
                Err(e) => return Err(xerr(e, timeout)),
            }
            loop {
                let s = &mut self.slots[i];
                let hw = BusAddr(s.out.endpoint(dci_).dequeue_pointer);
                let ring = match ep {
                    None => &mut s.ep0,
                    Some(e) => &mut s.rings[e],
                };
                let Some(token) = ring.oldest() else { break };
                match ring.cancel(hal, token, hw) {
                    Some(CancelAction::SetDequeue { dequeue, dcs }) => {
                        self.command(
                            hal,
                            Command::SetTrDequeuePointer {
                                slot_id: slot,
                                ep_id: dci_,
                                stream_id: 0,
                                pointer: dequeue.0,
                                dcs,
                                sct: 0,
                            },
                        )
                        .await
                        .map_err(|e| xerr(e, timeout))?;
                    }
                    Some(CancelAction::NoOped) => {}
                    None => break,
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

impl<M: Mmio, D: DmaBuffer, const SLOTS: usize, const EPS: usize> HostController
    for XhciHost<M, D, SLOTS, EPS>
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
    async fn enable_device<H: Hal>(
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
    async fn address_device_bsr<H: Hal>(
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
    async fn address_device<H: Hal>(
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
    async fn set_ep0_max_packet<H: Hal>(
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
    async fn control<H: Hal>(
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
        let r = pure_hw::wait::wait_for(hal, timeout, poll, || {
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
        match r {
            Ok(c) => {
                if self.slots[i].ep0_halted.is_some() {
                    self.recover_halt(hal, i, None, timeout).await?;
                }
                c.status.map(|()| c.transferred)
            }
            Err(t) => {
                self.cancel_all(hal, i, None, timeout).await?;
                Err(TransferError::Timeout(t))
            }
        }
    }

    /// Configure Endpoint with every current endpoint dropped and
    /// `endpoints` added (`xhci_check_bandwidth` over the core's drop/add
    /// lists, `xhci_endpoint_init` for each context).
    async fn configure_endpoints<H: Hal>(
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
                    .is_set(pure_xhci::regs::Hccparams2::LEC),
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
                s.rings[e].abandon_all();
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
    async fn update_hub_device<H: Hal>(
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
    async fn reset_device<H: Hal>(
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
            Ok(_) | Err(pure_xhci::Error::Command(CompletionCode::ContextStateError)) => {}
            Err(e) => return Err(xerr(e, timeout)),
        }
        let s = &mut self.slots[i];
        for e in 0..EPS {
            if s.eps[e].address != 0 {
                s.rings[e].abandon_all();
            }
        }
        s.eps = [Ep::default(); EPS];
        s.ep0.abandon_all();
        s.ep0_halted = None;
        while self.inbox.take(|c| c.device == dev).is_some() {}
        Ok(())
    }

    /// Disable Slot and release the slot's memory (`xhci_free_dev`).
    async fn disable_device<H: Hal>(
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
    async fn reset_endpoint<H: Hal>(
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
    fn submit<H: Hal>(
        &mut self,
        hal: &H,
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
        let req = BulkRequest {
            buffer: xfer.data.addr,
            len: xfer.data.len,
            dir_in: xfer.endpoint & 0x80 != 0,
            max_packet: ep.max_packet,
            token: xfer.token,
            event_data: None,
            interrupter: 0,
        };
        s.rings[e]
            .queue_bulk(hal, &req)
            .map_err(|e| xerr(e, Duration::ZERO))?;
        self.ctrl.doorbells().ring(hal, dev.0, ep.dci, 0);
        Ok(())
    }

    fn poll<H: Hal>(&mut self, hal: &H) -> bool {
        self.service(hal)
    }

    fn take_completion(&mut self, dev: DeviceHandle, endpoint: u8) -> Option<Completion> {
        self.inbox
            .take(|c| c.device == dev && c.endpoint == endpoint)
    }

    fn take_any_completion(&mut self) -> Option<Completion> {
        self.inbox.take(|_| true)
    }

    async fn cancel<H: Hal>(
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

    fn take_port_changes(&mut self) -> u64 {
        core::mem::take(&mut self.inbox.port_changes)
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
