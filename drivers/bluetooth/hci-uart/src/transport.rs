//! Nonblocking HCI queues, full duplex serial polling and runtime sleep.
//!
//! linux: hci_uart.h, hci_serdev.c, hci_uart_write_work, hci_bcm.c
//! bcm_suspend_device and hci_qca.c qca_enqueue, qca_suspend. The UART
//! always sees a single uninterrupted H:4 frame. Wake acknowledgements
//! can preempt an unsent frame, never a partially accepted one.
use crate::{
    Controller, Error, Fault, Identity, Invalid, Result, State, Wait,
    ctrl::drain,
    error::{serial, transport},
    ibs::{Action, Ibs},
    qca::Chip,
    wire::{self, Frame, Protocol, Signal, peri::Request, qca::Baud},
};
use bt_hci::{Event, Opcode, Packet, PacketType, Transport, XportError, wire::cmd::CommandHeader};
use hw::{Barrier, Clock, Hal, Instant, Segment, lifecycle::enter, wait};
use uart::{Flow, Line, Uart};

/// QCA_PRE_SHUTDOWN_CMD.
const SHUTDOWN: Opcode = Opcode(0xfc08);

/// Physical wake controls. The provider translates board polarities.
pub trait Wake {
    /// Is the two-wire handshake available?
    fn available(&self) -> bool;
    /// Drive DEVICE_WAKE.
    fn set(&mut self, active: bool) -> Result<()>;
    /// HOST_WAKE is asserted or still in its hold interval.
    fn busy(&mut self, now: Instant) -> Result<bool>;
}
/// No out-of-band pins. Suitable for standard H:4 or in-band sleep.
pub struct NoWake;
impl Wake for NoWake {
    fn available(&self) -> bool {
        false
    }
    fn set(&mut self, _: bool) -> Result<()> {
        Err(Invalid::Wake.into())
    }
    fn busy(&mut self, _: Instant) -> Result<bool> {
        Err(Invalid::Wake.into())
    }
}
/// Payload reader for clients using only commands and receive traffic.
#[must_use]
pub const fn command_only(_: Segment, _: &mut [u8]) -> bool {
    false
}

#[derive(Clone, Copy, Debug)]
pub(crate) enum Power {
    Plain,
    OutOfBand {
        awake: bool,
        ready: Instant,
        idle: Instant,
    },
    InBand(Ibs),
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Head {
    Data,
    Command,
}

/// Data completion returned once for every accepted payload.
pub type Completion = (u32, core::result::Result<(), XportError>);

pub(crate) struct Queue<'a> {
    pub(crate) command: [u8; 259],
    cmd_len: usize,
    data: &'a mut [u8],
    len: usize,
    token: u32,
    head: Option<Head>,
    offset: usize,
    done: Option<Completion>,
}
impl<'a> Queue<'a> {
    pub(crate) const fn new(data: &'a mut [u8]) -> Self {
        Self {
            command: [0; 259],
            cmd_len: 0,
            data,
            len: 0,
            token: 0,
            head: None,
            offset: 0,
            done: None,
        }
    }
    fn pending(&self) -> bool {
        self.head.is_some()
    }
    pub(crate) fn cancel(&mut self, e: XportError) {
        if self.len != 0 {
            self.done = Some((self.token, Err(e)));
        }
        self.data[..self.len].fill(0);
        self.command.fill(0);
        self.len = 0;
        self.cmd_len = 0;
        self.offset = 0;
        self.head = None;
    }
    fn put_command(&mut self, packet: &[u8]) -> core::result::Result<(), XportError> {
        if self.cmd_len != 0 {
            return Err(XportError::Busy);
        }
        if !wire::valid_tx(PacketType::Command, packet) {
            return Err(XportError::Corrupt);
        }
        self.cmd_len = packet.len() + 1;
        self.command[0] = PacketType::Command as u8;
        self.command[1..self.cmd_len].copy_from_slice(packet);
        self.head.get_or_insert(Head::Command);
        Ok(())
    }
    /// Queue a request to the peripheral core in the command slot.
    fn put_request(&mut self, request: Request<'_>) -> Result<()> {
        if self.cmd_len != 0 {
            return Err(Invalid::State.into());
        }
        self.cmd_len = request.encode(&mut self.command).ok_or(Invalid::Frame)?;
        self.head.get_or_insert(Head::Command);
        Ok(())
    }
    fn put_data(
        &mut self,
        read: &mut impl FnMut(Segment, &mut [u8]) -> bool,
        kind: PacketType,
        packet: Segment,
        token: u32,
    ) -> core::result::Result<(), XportError> {
        if self.len != 0 || self.done.is_some() {
            return Err(XportError::Busy);
        }
        if !matches!(kind, PacketType::Acl | PacketType::Sco | PacketType::Iso) {
            return Err(XportError::NoEndpoint);
        }
        let n = packet.len as usize;
        if n < kind.header_len()
            || n >= self.data.len()
            || packet.addr.0.checked_add(u64::from(packet.len)).is_none()
        {
            return Err(XportError::Corrupt);
        }
        let out = &mut self.data[1..=n];
        if !read(packet, out) {
            out.fill(0);
            return Err(XportError::Io);
        }
        if !wire::valid_tx(kind, out) {
            out.fill(0);
            return Err(XportError::Corrupt);
        }
        self.data[0] = kind as u8;
        self.len = n + 1;
        self.token = token;
        self.head.get_or_insert(Head::Data);
        Ok(())
    }
    /// Return true on the final byte of a packet.
    fn write<U: Uart + ?Sized>(&mut self, u: &mut U) -> Result<bool> {
        let Some(head) = self.head else {
            return Ok(false);
        };
        let frame = match head {
            Head::Command => &mut self.command[..self.cmd_len],
            Head::Data => &mut self.data[..self.len],
        };
        let n = u.write(&frame[self.offset..]).map_err(serial)?;
        if n > frame.len() - self.offset {
            return Err(Fault::Count.into());
        }
        self.offset += n;
        if self.offset != frame.len() {
            return Ok(false);
        }
        frame.fill(0);
        self.offset = 0;
        self.head = match head {
            Head::Data => {
                self.done = Some((self.token, Ok(())));
                self.len = 0;
                (self.cmd_len != 0).then_some(Head::Command)
            }
            Head::Command => {
                self.cmd_len = 0;
                (self.len != 0).then_some(Head::Data)
            }
        };
        Ok(true)
    }
}

/// Short-lived transport view. Recreating the view preserves partial
/// packets, queued completions, handshakes and timers in the controller.
pub struct Port<'p, 'a, U: ?Sized, C: ?Sized, R, W> {
    ctrl: &'p mut Controller<'a>,
    uart: &'p mut U,
    clock: &'p C,
    payload: R,
    wake: W,
}

impl<'a> Controller<'a> {
    /// Bind a running UART, monotonic clock and payload reader. The clock
    /// must share the HAL's epoch. The reader copies the entire packet
    /// at `Segment`, including its HCI header and excluding its indicator.
    /// Return false for unavailable mappings. The caller synchronizes
    /// the bytes for CPU access before the submission.
    pub fn port<
        'p,
        U: Uart + ?Sized,
        C: Clock + ?Sized,
        R: FnMut(Segment, &mut [u8]) -> bool,
        W: Wake,
    >(
        &'p mut self,
        uart: &'p mut U,
        clock: &'p C,
        payload: R,
        wake: W,
    ) -> Port<'p, 'a, U, C, R, W> {
        Port {
            ctrl: self,
            uart,
            clock,
            payload,
            wake,
        }
    }
    /// Take the next token after its last byte reached the UART, or
    /// after a latched failure or reset cancelled its transmission.
    pub fn take_sent(&mut self) -> Option<Completion> {
        self.queue.done.take()
    }
    /// Current in-band clock votes when the feature is enabled.
    #[must_use]
    pub const fn ibs(&self) -> Option<Ibs> {
        match self.power {
            Power::InBand(ibs) => Some(ibs),
            _ => None,
        }
    }
    /// Hand off a wake character consumed by a gated UART's wake logic.
    /// Call only for a confirmed lost WAKE_IND byte at a packet boundary.
    pub fn wake_indication(&mut self, now: Instant) -> Result<()> {
        if !self.rx.idle()
            || !matches!(
                self.state,
                State::Suspended | State::Running | State::Suspending
            )
        {
            return Err(Invalid::State.into());
        }
        let Power::InBand(ibs) = &mut self.power else {
            return Err(Invalid::State.into());
        };
        ibs.received(now, Signal::Wake);
        Ok(())
    }
}

impl<U: Uart + ?Sized, C: Clock + ?Sized, R: FnMut(Segment, &mut [u8]) -> bool, W: Wake>
    Port<'_, '_, U, C, R, W>
{
    /// Inspect the running controller, including pending clock votes.
    #[must_use]
    pub const fn controller(&self) -> &Controller<'_> {
        self.ctrl
    }
    /// Deliver an externally decoded wake indication.
    pub fn wake_indication(&mut self) -> Result<()> {
        self.ctrl.wake_indication(self.clock.now())
    }
    /// Service by this deadline even when FIFO interrupt delivery stops.
    /// Incoming empty-to-nonempty transitions still require polling or IRQ.
    #[must_use]
    pub fn deadline(&self) -> Option<Instant> {
        if self.ctrl.state != State::Running || self.ctrl.failure.is_some() {
            return None;
        }
        let c = &self.ctrl;
        let now = self.clock.now();
        let retry = now.saturating_add(c.cfg.timeouts.output.poll);
        let buffered = c.queue.pending() || !c.rx.idle() || c.rx_more;
        let due = match c.power {
            Power::InBand(ibs) if ibs.ack_pending() => Some(retry),
            Power::InBand(ibs) => ibs.deadline(),
            Power::OutOfBand {
                awake: true, ready, ..
            } if c.queue.pending() => Some(ready),
            Power::OutOfBand {
                awake: true, idle, ..
            } => Some(idle),
            _ => None,
        };
        if buffered {
            Some(due.filter(|&d| d > now).map_or(retry, |d| d.min(retry)))
        } else {
            due
        }
    }
    fn running(&self) -> core::result::Result<(), XportError> {
        if let Some(error) = self.ctrl.failure {
            return Err(transport(error));
        }
        if self.ctrl.state != State::Running {
            return Err(XportError::NotOpen);
        }
        Ok(())
    }
    fn fail(&mut self, e: Error) -> XportError {
        self.ctrl.failure = Some(e);
        self.ctrl.queue.cancel(transport(e));
        transport(e)
    }
    /// One TX FIFO service step, including a wake or idle transition.
    /// [`Transport::recv`] already calls this. Useful on TX-only interrupts.
    pub fn service_tx(&mut self) -> core::result::Result<(), XportError> {
        self.running()?;
        self.transmit(false).map_err(|e| self.fail(e))
    }
    fn transmit(&mut self, force_idle: bool) -> Result<()> {
        let now = self.clock.now();
        let c = &mut *self.ctrl;
        let pending = c.queue.pending();
        if c.queue.offset == 0 {
            match &mut c.power {
                Power::Plain => {}
                Power::OutOfBand { awake, ready, idle } => {
                    if !pending {
                        if *awake && now >= *idle && self.uart.tx_idle().map_err(serial)? {
                            self.wake.set(false)?;
                            *awake = false;
                        }
                        return Ok(());
                    }
                    if !*awake {
                        self.wake.set(true)?;
                        *awake = true;
                        *ready = now.saturating_add(c.cfg.timeouts.wake);
                    }
                    if now < *ready {
                        return Ok(());
                    }
                }
                Power::InBand(ibs) => match ibs.action(now, pending, force_idle)? {
                    Action::Idle => return Ok(()),
                    Action::Data => {}
                    Action::Send(signal) => {
                        if signal == Signal::Sleep && !self.uart.tx_idle().map_err(serial)? {
                            return Ok(());
                        }
                        match self.uart.write(&[signal as u8]).map_err(serial)? {
                            0 => {}
                            1 => ibs.sent(now, signal),
                            _ => return Err(Fault::Count.into()),
                        }
                        return Ok(());
                    }
                },
            }
        }
        if c.queue.write(self.uart)? {
            match &mut c.power {
                Power::OutOfBand { idle, .. } => *idle = now.saturating_add(c.cfg.timeouts.tx_idle),
                Power::InBand(ibs) => ibs.activity(now),
                Power::Plain => {}
            }
        }
        Ok(())
    }
    fn service(&mut self, force_idle: bool) -> Result<Option<Frame>> {
        let frame = self.ctrl.receive(self.uart)?;
        match (frame, &mut self.ctrl.power) {
            (Some(Frame::Ibs(signal)), Power::InBand(ibs)) => {
                ibs.received(self.clock.now(), signal);
            }
            (Some(frame @ Frame::Peripheral(_)), _) => self.ctrl.note(frame),
            _ => {}
        }
        self.transmit(force_idle)?;
        Ok(frame)
    }
    fn quiet(&mut self, force: bool, deliver: &mut impl FnMut(Packet<'_>)) -> Result<bool> {
        if let Some(frame) = self.service(force)?
            && let Some(packet) = self.ctrl.rx.packet(frame)
        {
            deliver(packet);
        }
        if self.ctrl.queue.pending() || !self.ctrl.rx.idle() || self.ctrl.rx_more {
            return Ok(false);
        }
        if force && self.ctrl.ibs().is_some_and(|ibs| !ibs.asleep()) {
            return Ok(false);
        }
        self.uart.tx_idle().map_err(serial)
    }
    async fn settle<H: Hal>(
        &mut self,
        h: &H,
        force: bool,
        mut deliver: impl FnMut(Packet<'_>),
    ) -> Result<()> {
        let t = self.ctrl.cfg.timeouts;
        let (label, bound) = if force {
            (Wait::Suspend, t.suspend)
        } else {
            (Wait::Close, t.close)
        };
        wait::until(h, label, bound, || match self.quiet(force, &mut deliver) {
            Ok(false) => None,
            Ok(true) => Some(Ok(())),
            Err(e) => Some(Err(e)),
        })
        .await?
    }
    /// Suspend a quiescent link. Deliver traffic that arrives while
    /// waiting for a final IBS sleep indication. A timeout leaves the
    /// transport running. Use [`Self::resume`] after cancellation.
    pub async fn suspend<H: Hal>(&mut self, h: &H, deliver: impl FnMut(Packet<'_>)) -> Result<()> {
        if self.running().is_err() || self.ctrl.queue.pending() {
            return Err(Invalid::State.into());
        }
        if matches!(self.ctrl.power, Power::OutOfBand { .. }) && self.wake.busy(h.now())? {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.ctrl.state, State::Suspending);
        if let Err(e) = self.settle(h, true, deliver).await {
            if matches!(e, Error::Timeout { .. }) {
                enter(h, &mut self.ctrl.state, State::Running);
            } else {
                self.ctrl.failed(h, e);
            }
            return Err(e);
        }
        if let Power::OutOfBand { .. } = self.ctrl.power {
            match self.park(h).await {
                Ok(false) => {
                    // HOST_WAKE raced the handoff to manual RTS. Undo both
                    // pin changes before letting the caller poll for RX.
                    self.resume(h).await?;
                    return Err(Invalid::State.into());
                }
                Ok(true) => {}
                Err(e) => {
                    self.ctrl.failed(h, e);
                    return Err(e);
                }
            }
        }
        enter(h, &mut self.ctrl.state, State::Suspended);
        Ok(())
    }
    /// Tell a WCN7850 or WCN786x that its power is about to go. The radio
    /// needs a power cycle afterwards, also if this fails. Drop the port,
    /// remove power and call [`Controller::after_reset`].
    ///
    /// A WCN7850 gets one command. On a WCN786x the peripheral core may go
    /// on for UWB, so Bluetooth is reset, told, stopped there and left at
    /// the power-on speed.
    /// linux: qca_hci_shutdown, qca_send_pre_shutdown_cmd. Stock:
    /// DataHandler::Close and sendCommandWait, UartController::Cleanup.
    pub async fn shutdown<H: Hal>(&mut self, h: &H) -> Result<()> {
        let Some(Identity::Wcn(chip, _)) = self.ctrl.id else {
            return Err(Invalid::State.into());
        };
        if self.running().is_err() || self.ctrl.queue.pending() {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.ctrl.state, State::Loading);
        if chip == Chip::Wcn7850 {
            self.last_command(h, SHUTDOWN).await?;
            wait::delay(h, self.ctrl.cfg.timeouts.shutdown).await;
            return Ok(());
        }
        self.last_command(h, Opcode::RESET).await?;
        self.last_command(h, SHUTDOWN).await?;
        self.deactivate(h).await?;
        self.slow_down(h).await?;
        match self.settle(h, true, |_| {}).await {
            // The stock library does not insist on the radio's sleep byte.
            Ok(()) | Err(Error::Timeout { .. }) => Ok(()),
            Err(e) => Err(e),
        }
    }
    /// Send a command without parameters and wait for its completion. The
    /// status does not matter any more.
    async fn last_command<H: Hal>(&mut self, h: &H, opcode: Opcode) -> Result<()> {
        let packet = CommandHeader { opcode, plen: 0 };
        let queued = self.ctrl.queue.put_command(&packet.to_bytes());
        queued.map_err(|_| Invalid::Frame)?;
        let bound = self.ctrl.cfg.timeouts.command;
        wait::until(h, Wait::Command, bound, || {
            match self.acknowledged(opcode) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    fn acknowledged(&mut self, sent: Opcode) -> Result<bool> {
        let Some(packet) = self.service(false)?.and_then(|f| self.ctrl.rx.packet(f)) else {
            return Ok(false);
        };
        Ok(packet.kind == PacketType::Event
            && matches!(
                Event::parse(packet.bytes),
                Ok(Event::CmdComplete { opcode, .. }) if opcode == sent
            ))
    }
    async fn deactivate<H: Hal>(&mut self, h: &H) -> Result<()> {
        self.ctrl.notes = crate::ctrl::Notes::default();
        self.ctrl.queue.put_request(Request::Activate(false))?;
        let bound = self.ctrl.cfg.timeouts.command;
        wait::until(h, Wait::Activate, bound, || {
            if let Err(e) = self.service(false) {
                return Some(Err(e));
            }
            let notes = self.ctrl.notes;
            match (notes.active, notes.refused) {
                (Some(false), _) => Some(Ok(())),
                (_, Some((_, status))) => Some(Err(Fault::Status(status).into())),
                _ => None,
            }
        })
        .await?
    }
    /// Return both ends to the power-on speed.
    async fn slow_down<H: Hal>(&mut self, h: &H) -> Result<()> {
        let line = self.ctrl.info.ok_or(Invalid::State)?.line;
        if line.baud == Baud::BOOT.rate() {
            return Ok(());
        }
        let request = Request::Speed(Baud::BOOT);
        self.ctrl.queue.put_request(request)?;
        let bound = self.ctrl.cfg.timeouts.output;
        wait::until(h, Wait::Output, bound, || match self.service(false) {
            Ok(_) if self.ctrl.queue.pending() => None,
            Ok(_) => Some(Ok(())),
            Err(e) => Some(Err(e)),
        })
        .await??;
        drain(self.uart, h, bound).await?;
        wait::delay(h, self.ctrl.cfg.timeouts.speed_hold).await;
        let slow = Line::new(Baud::BOOT.rate(), line.flow);
        self.uart.set_line(h, slow).await.map_err(serial)?;
        self.ctrl.baud = Baud::BOOT;
        let bound = self.ctrl.cfg.timeouts.command;
        wait::until(h, Wait::Speed, bound, || {
            match self.service(false) {
                Err(Error::Gone) => return Some(Err(Error::Gone)),
                // What arrived during the change is noise.
                Err(_) => self.ctrl.rx.reset(Protocol::Peripheral),
                Ok(_) => {}
            }
            let done = self.ctrl.notes.done;
            done.filter(|(id, _)| *id == request.id()).map(|_| Ok(()))
        })
        .await?
    }
    async fn park<H: Hal>(&mut self, h: &H) -> Result<bool> {
        let line = self.ctrl.info.ok_or(Invalid::State)?.line;
        self.uart
            .set_line(
                h,
                Line {
                    flow: Flow::Hold,
                    ..line
                },
            )
            .await
            .map_err(serial)?;
        self.wake.set(false)?;
        if let Power::OutOfBand { awake, .. } = &mut self.ctrl.power {
            *awake = false;
        }
        wait::delay(h, self.ctrl.cfg.timeouts.wake).await;
        Ok(!self.wake.busy(h.now())?)
    }
    /// Restore the host clocks before resuming. Re-entering this method
    /// after cancellation repeats the wake interval safely.
    pub async fn resume<H: Hal>(&mut self, h: &H) -> Result<()> {
        if !matches!(
            self.ctrl.state,
            State::Suspended | State::Suspending | State::Resuming
        ) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.ctrl.state, State::Resuming);
        if let Err(e) = self.unpark(h).await {
            self.ctrl.failed(h, e);
            return Err(e);
        }
        enter(h, &mut self.ctrl.state, State::Running);
        Ok(())
    }
    async fn unpark<H: Hal>(&mut self, h: &H) -> Result<()> {
        if let Power::OutOfBand { .. } = self.ctrl.power {
            self.wake.set(true)?;
            wait::delay(h, self.ctrl.cfg.timeouts.wake).await;
            let line = self.ctrl.info.ok_or(Invalid::State)?.line;
            self.uart.set_line(h, line).await.map_err(serial)?;
            self.ctrl.power = Power::OutOfBand {
                awake: true,
                ready: h.now(),
                idle: h.now().saturating_add(self.ctrl.cfg.timeouts.tx_idle),
            };
        }
        self.transmit(false)
    }
    fn attach<H: Hal>(&mut self, h: &H) -> core::result::Result<(), XportError> {
        if self.ctrl.state != State::Ready {
            return Err(XportError::NotOpen);
        }
        if matches!(self.ctrl.power, Power::OutOfBand { .. }) && !self.wake.available() {
            return Err(XportError::NoEndpoint);
        }
        enter(h, &mut self.ctrl.state, State::Running);
        Ok(())
    }
    async fn detach<H: Hal>(&mut self, h: &H) -> Result<()> {
        if let Some(e) = self.ctrl.failure {
            return Err(e);
        }
        if self.ctrl.state == State::Ready {
            return Ok(());
        }
        if self.ctrl.state == State::Suspended {
            self.resume(h).await?;
        }
        if !matches!(self.ctrl.state, State::Running | State::Closing) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.ctrl.state, State::Closing);
        self.settle(h, false, |_| {}).await?;
        drain(self.uart, h, self.ctrl.cfg.timeouts.output).await?;
        enter(h, &mut self.ctrl.state, State::Ready);
        Ok(())
    }
}

impl<U: Uart + ?Sized, C: Clock + ?Sized, R: FnMut(Segment, &mut [u8]) -> bool, W: Wake> Transport
    for Port<'_, '_, U, C, R, W>
{
    fn open<H: Hal>(
        &mut self,
        h: &H,
    ) -> impl Future<Output = core::result::Result<(), XportError>> {
        core::future::ready(self.attach(h))
    }
    async fn close<H: Hal>(&mut self, h: &H) -> core::result::Result<(), XportError> {
        if let Err(e) = self.detach(h).await {
            self.ctrl.failed(h, e);
            return Err(self.fail(e));
        }
        Ok(())
    }
    fn send_command<H: Hal>(
        &mut self,
        _: &H,
        packet: &[u8],
    ) -> impl Future<Output = core::result::Result<(), XportError>> {
        core::future::ready(
            self.running()
                .and_then(|()| self.ctrl.queue.put_command(packet))
                .and_then(|()| self.service_tx()),
        )
    }
    fn send_data<H: Barrier>(
        &mut self,
        _: &H,
        kind: PacketType,
        packet: Segment,
        token: u32,
    ) -> core::result::Result<(), XportError> {
        self.running()?;
        self.ctrl
            .queue
            .put_data(&mut self.payload, kind, packet, token)?;
        // The payload was accepted into staging. Even an immediate
        // transmitter fault returns its token through take_sent.
        if let Err(e) = self.transmit(false) {
            self.fail(e);
        }
        Ok(())
    }
    fn recv<H: Barrier>(&mut self, _: &H) -> core::result::Result<Option<Packet<'_>>, XportError> {
        self.running()?;
        match self.service(false) {
            Ok(Some(frame)) => Ok(self.ctrl.rx.packet(frame)),
            Ok(None) => Ok(None),
            Err(Error::Device(Fault::Length(_) | Fault::Indicator(_))) => Err(XportError::Corrupt),
            Err(e) => Err(self.fail(e)),
        }
    }
    fn take_sent(&mut self) -> Option<Completion> {
        self.ctrl.take_sent()
    }
}
