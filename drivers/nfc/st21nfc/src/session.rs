//! Managed NCI packet service. One worker owns commands, credit
//! counters and the control notification assembler. Route received
//! data packets to one [`nci::Assembly`] per connection in the caller.
//!
//! AOSP: nci_hmsgs.cc, nci_hrcv.cc and nfc_ncif.cc. Linux:
//! net/nfc/nci/{core,data,ntf,rsp}.c. Wake the worker from a masked
//! parent IRQ. Drain complete packets, resample the level, then unmask.
use crate::{
    Controller, Error, Fault, Invalid, Port, Result, Wait,
    ctrl::wire_error,
    irq::{Event, IrqHandle},
};
use gpio::Gpio;
use hw::{Diag, Sleep, error::BusError, wait::Paced};
use i2c::I2c;
use nci::{
    Assembly, Command, Info, Packet, Response, Tag,
    connection::{Connection, HCI, Links, RF},
    op,
    rf::{Activation, Deactivate, Mode},
};

/// Current RF link, including an off-host link. A deactivation
/// notification invalidates these fields and the RF data connection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Active {
    /// Discovery identifier.
    pub id: u8,
    /// RF protocol.
    pub protocol: u8,
    /// Host or direct RF interface.
    pub interface: u8,
    /// Current data exchange mode.
    pub mode: Mode,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Advance {
    Off,
    Eligible,
    Authorized,
    Spent,
}
impl Advance {
    fn settle(&mut self, links: &mut Links) -> Result<()> {
        if links
            .get(HCI)
            .is_some_and(|c| c.available().is_some_and(|n| n > 0))
        {
            if *self == Self::Spent {
                links.take(HCI).map_err(wire_error)?;
            }
            *self = Self::Off;
        }
        Ok(())
    }
}

/// Temporary exclusive claim. Retain this value for the lifetime of
/// the credit counters. A second managed session requires a fresh
/// initialization or explicit handoff.
pub struct Session<'a> {
    controller: &'a mut Controller,
    info: Info,
    notices: Assembly<'a>,
    links: Links,
    hci: bool,
    advance: Advance,
    dynamic: u8,
    active: Option<Active>,
    submitted: usize,
}
impl Controller {
    /// Bind a just-initialized controller, including any static HCI link.
    /// Supply storage for the largest expected control notification.
    pub fn session<'a>(&'a mut self, notifications: &'a mut [u8]) -> Result<Session<'a>> {
        self.check()?;
        let (info, hci) = self.negotiated.ok_or(Invalid::State)?;
        self.adopt(info, hci, notifications)
    }
    /// Bind an externally initialized, quiescent endpoint. Use
    /// [`Controller::handoff`] first. There must be no active RF
    /// session, dynamic connections or unconsumed credits.
    pub fn adopt<'a>(
        &'a mut self,
        info: Info,
        hci: Option<Connection>,
        notifications: &'a mut [u8],
    ) -> Result<Session<'a>> {
        self.check()?;
        self.config.timeouts.validate()?;
        if info.max_control == 0 || !matches!(info.version >> 4, 1 | 2) || notifications.is_empty()
        {
            return Err(Invalid::Packet.into());
        }
        if hci.is_some() != (info.version >> 4 == 2 && info.features & 8 != 0)
            || hci.is_some_and(|c| c.id() != HCI)
        {
            return Err(Invalid::Packet.into());
        }
        let mut links = Links::EMPTY;
        if let Some(c) = hci {
            links.open(c).map_err(Invalid::Wire)?;
        }
        self.negotiated = None;
        Ok(Session {
            controller: self,
            info,
            links,
            notices: Assembly::new(notifications),
            hci: hci.is_some(),
            advance: if hci.is_some_and(|c| c.available() == Some(0)) {
                Advance::Eligible
            } else {
                Advance::Off
            },
            dynamic: 0,
            active: None,
            submitted: 0,
        })
    }
}
impl Drop for Session<'_> {
    fn drop(&mut self) {
        // No I/O. The next fragment alone cannot recover a dropped prefix.
        self.controller.transaction |= self.notices.pending().is_some();
    }
}
impl Session<'_> {
    /// Physical transport state, including [`Controller::must_reset`].
    pub const fn controller(&self) -> &Controller {
        self.controller
    }
    /// Negotiated command and routing limits.
    pub const fn info(&self) -> Info {
        self.info
    }
    /// Current RF endpoint.
    pub const fn active(&self) -> Option<Active> {
        self.active
    }
    /// Current limits and credits. Treat snapshots as informational.
    pub fn connection(&self, id: u8) -> Option<Connection> {
        self.links.get(id)
    }
    /// Opt into the ST HCI startup workaround immediately after
    /// [`Controller::wake`] reports zero initial credits. An affected
    /// part accepts exactly one HCI packet in advance. The first
    /// eventual credit repays this packet. [`Self::connection`] always
    /// reports real credits, excluding this single advance.
    ///
    /// AOSP: hal_wrapper.cc, HAL_WRAPPER_STATE_NFC_ENABLE_ON and
    /// mHciCreditLent. Use only for chips requiring this workaround.
    pub fn advance_hci(&mut self) -> Result<()> {
        self.controller.check()?;
        if self.advance != Advance::Eligible {
            return Err(Invalid::State.into());
        }
        self.advance = Advance::Authorized;
        Ok(())
    }
    /// Bytes submitted for the most recent data message. This is
    /// transport progress only, without application-level acknowledgment.
    pub const fn submitted(&self) -> usize {
        self.submitted
    }
    /// Dispatch a sampled IRQ on the worker.
    pub fn on_irq(&mut self, event: Event) -> Result<()> {
        self.controller.on_irq(event)
    }
    /// Re-enable delivery after draining a level or rising-edge IRQ.
    /// See [`Controller::arm_data`] for parent synchronization.
    pub fn arm_data<G: gpio::Interrupt<Pin: Eq, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        lines: IrqHandle<G::Pin>,
        mode: crate::irq::Mode,
    ) -> Result<gpio::Level> {
        self.controller.arm_data(g, lines, mode)
    }
    /// Check the live data level before unmasking the parent IRQ.
    pub fn resample<G: Gpio<Error: BusError> + ?Sized>(
        &mut self,
        g: &G,
        lines: IrqHandle<G::Pin>,
    ) -> Result<bool> {
        self.controller.resample(g, lines)
    }
    /// Enter wake-only mode at a control message boundary.
    pub fn suspend<G: Gpio<Error: BusError> + ?Sized>(
        &mut self,
        g: &G,
        h: &(impl Diag + ?Sized),
        lines: IrqHandle<G::Pin>,
    ) -> Result<()> {
        if self.notices.pending().is_some() {
            return Err(Invalid::Pending.into());
        }
        self.controller.suspend(g, h, lines)
    }
    /// Restore the worker and return pending work.
    pub fn resume<G: Gpio<Error: BusError> + ?Sized>(
        &mut self,
        g: &G,
        h: &(impl Diag + ?Sized),
        lines: IrqHandle<G::Pin>,
    ) -> Result<bool> {
        self.controller.resume(g, h, lines)
    }
    fn dispatch(
        &mut self,
        packet: Packet<'_>,
        notify: &mut impl FnMut(Packet<'_>),
        waiting: Option<u8>,
    ) -> Result<()> {
        match packet.tag {
            Tag::Data(id) => {
                if self.links.get(id).is_none() {
                    return Err(Fault::Closed(id).into());
                }
                notify(packet);
            }
            Tag::Notification(code) => {
                if let Some(data) = self.notices.push(packet).map_err(wire_error)? {
                    let result = notice(
                        &mut self.links,
                        &mut self.active,
                        &mut self.advance,
                        code,
                        data,
                        waiting,
                    );
                    notify(Packet {
                        tag: packet.tag,
                        more: false,
                        payload: data,
                    });
                    result?;
                }
            }
            Tag::Response(_) | Tag::Command(_) => return Err(Fault::Response.into()),
        }
        Ok(())
    }
    async fn service<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        notify: &mut impl FnMut(Packet<'_>),
        waiting: Option<u8>,
    ) -> Result<bool> {
        let len = io.read(self.controller).await?;
        if len == 0 {
            return Ok(false);
        }
        let p = Packet::parse(&io.scratch[..len]).map_err(wire_error)?;
        self.dispatch(p, notify, waiting)?;
        Ok(true)
    }
    /// Read at most one incoming packet. Deliver complete notifications
    /// and individual data fragments. False indicates no packet was ready.
    pub async fn pump<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<bool> {
        self.controller.check()?;
        self.controller.transaction = true;
        let received = self.service(io, &mut notify, None).await?;
        self.controller.transaction = false;
        Ok(received)
    }
    fn validate(&self, command: Command<'_>, capacity: usize) -> Result<()> {
        match command.opcode {
            op::RESET | op::INIT => return Err(Invalid::State.into()),
            op::CREATE => {
                if self.dynamic >= self.info.max_connections {
                    return Err(Invalid::Connections.into());
                }
                let (_, parameters) = command.payload.split_first().ok_or(Invalid::Packet)?;
                nci::params::List::counted(parameters).map_err(Invalid::Wire)?;
                if capacity < 4 {
                    return Err(Invalid::Reply(4).into());
                }
            }
            op::CLOSE => {
                let &[id] = command.payload else {
                    return Err(Invalid::Packet.into());
                };
                if id == RF || id == HCI && self.hci || self.links.get(id).is_none() {
                    return Err(Invalid::Connection(id).into());
                }
            }
            _ => {}
        }
        if capacity == 0 {
            return Err(Invalid::Reply(1).into());
        }
        Ok(())
    }
    fn acknowledge(&mut self, command: Command<'_>, reply: Response<'_>) -> Result<()> {
        if reply.status != 0 {
            return Ok(());
        }
        match command.opcode {
            op::CREATE => {
                let c = Connection::created(reply.parameters).map_err(wire_error)?;
                self.links.open(c).map_err(wire_error)?;
                self.dynamic += 1;
            }
            op::CLOSE => {
                self.links
                    .close(command.payload[0])
                    .ok_or(Fault::Response)?;
                self.dynamic = self.dynamic.checked_sub(1).ok_or(Fault::Response)?;
            }
            _ => {}
        }
        Ok(())
    }
    /// Exchange one complete command. NCI status is returned separately
    /// from transport errors. The caller supplies response storage including
    /// the status byte. An oversized response is drained and reports its
    /// required size. Resolve any side effects before issuing another command.
    ///
    /// CORE_CONN_CREATE and CORE_CONN_CLOSE update the managed connection
    /// table on success. CORE_RESET and CORE_INIT belong to initialization.
    /// A dropped operation, timeout or ambiguous protocol error requires
    /// physical recovery. Never replay an application command blindly.
    pub async fn command<
        'd,
        B: I2c + ?Sized,
        H: Sleep + Diag + ?Sized,
        R: FnMut() -> Result<bool>,
    >(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        command: Command<'_>,
        dst: &'d mut [u8],
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<Response<'d>> {
        self.controller.check()?;
        self.validate(command, dst.len())?;
        let packets = command
            .packets(self.info.max_control)
            .map_err(Invalid::Wire)?;
        self.controller.transaction = true;
        for packet in packets {
            io.write(self.controller, packet).await?;
        }
        let mut used = 0usize;
        let mut wait = Paced::start(
            io.h,
            Wait::Response,
            self.controller.config.timeouts.response,
        );
        loop {
            let n = io.read(self.controller).await?;
            if n != 0 {
                let p = Packet::parse(&io.scratch[..n]).map_err(wire_error)?;
                if p.tag == Tag::Response(command.opcode) {
                    let end = used.checked_add(p.payload.len()).ok_or(Fault::Response)?;
                    if let Some(block) = dst.get_mut(used..end) {
                        block.copy_from_slice(p.payload);
                    }
                    used = end;
                    if !p.more {
                        break;
                    }
                } else {
                    self.dispatch(p, &mut notify, None)?;
                }
            }
            wait.not_yet(n as u32).await?;
        }
        wait.ready(());
        if used > dst.len() {
            if matches!(command.opcode, op::CREATE | op::CLOSE) {
                return Err(Fault::Response.into());
            }
            self.controller.transaction = false;
            return Err(Invalid::Reply(used).into());
        }
        let reply = Response::parse(&dst[..used]).map_err(wire_error)?;
        self.acknowledge(command, reply)?;
        self.controller.transaction = false;
        Ok(reply)
    }
    async fn credit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        id: u8,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<()> {
        if self.links.get(id).ok_or(Fault::Closed(id))?.available() != Some(0) {
            return Ok(());
        }
        let mut wait = Paced::start(io.h, Wait::Credit, self.controller.config.timeouts.response);
        loop {
            self.service(io, notify, Some(id)).await?;
            if self.links.get(id).ok_or(Fault::Closed(id))?.available() != Some(0) {
                wait.ready(());
                return Ok(());
            }
            wait.not_yet(id).await?;
        }
    }
    /// Send a data message using one credit per packet. While blocked,
    /// dispatch incoming data and notifications to the same sink as
    /// [`Self::pump`]. A credit timeout before the first submission is
    /// retryable. A partial message requires reset unless the controller
    /// closed that connection.
    pub async fn transmit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        id: u8,
        data: &[u8],
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<()> {
        self.controller.check()?;
        let c = self.links.get(id).ok_or(Invalid::Connection(id))?;
        let packets = c.packets(data).map_err(Invalid::Wire)?;
        self.submitted = 0;
        self.controller.transaction = true;
        for p in packets {
            if id == HCI && self.advance == Advance::Authorized {
                self.advance = Advance::Spent;
            } else if let Err(e) = self.credit(io, id, &mut notify).await {
                if matches!(
                    e,
                    Error::Timeout {
                        waiting_for: Wait::Credit,
                        ..
                    }
                ) && self.submitted == 0
                    || self.links.get(id).is_none()
                {
                    self.controller.transaction = false;
                }
                return Err(e);
            } else {
                self.links.take(id).map_err(wire_error)?;
            }
            io.write(self.controller, p).await?;
            self.submitted += p.payload.len();
        }
        self.controller.transaction = false;
        Ok(())
    }
}

fn notice(
    links: &mut Links,
    active: &mut Option<Active>,
    advance: &mut Advance,
    code: u16,
    data: &[u8],
    waiting: Option<u8>,
) -> Result<()> {
    match code {
        op::CREDITS => {
            links.replenish(data).map_err(wire_error)?;
            advance.settle(links)?;
        }
        op::ACTIVATED => {
            if active.is_some() {
                return Err(Fault::Response.into());
            }
            let a = Activation::parse(data).map_err(wire_error)?;
            if let Some(c) = a.connection {
                links.open(c).map_err(wire_error)?;
            }
            *active = Some(Active {
                id: a.id,
                protocol: a.protocol,
                interface: a.interface,
                mode: a.data_mode,
            });
        }
        op::DEACTIVATE => {
            Deactivate::parse(data).map_err(wire_error)?;
            links.close(RF);
            *active = None;
        }
        op::RESET => return Err(Fault::Reset.into()),
        op::INTERFACE_ERROR => {
            let &[status, id] = data else {
                return Err(Fault::Response.into());
            };
            if waiting == Some(id) {
                return Err(Fault::Status(status).into());
            }
        }
        op::GENERIC_ERROR => {
            let &[status] = data else {
                return Err(Fault::Response.into());
            };
            return Err(Fault::Status(status).into());
        }
        _ => {}
    }
    Ok(())
}

#[cfg(kani)]
#[kani::proof]
fn single_advance() {
    let n: u8 = kani::any();
    kani::assume(n != 255);
    let spent = kani::any();
    let mut advance = if spent {
        Advance::Spent
    } else {
        Advance::Authorized
    };
    let mut links = Links::EMPTY;
    links.open(Connection::new(HCI, 6, n).unwrap()).unwrap();
    advance.settle(&mut links).unwrap();
    advance.settle(&mut links).unwrap();
    assert_eq!(
        links.get(HCI).unwrap().available(),
        Some(n.saturating_sub(u8::from(spent)))
    );
    assert_eq!(advance == Advance::Off, n > 0);
}
