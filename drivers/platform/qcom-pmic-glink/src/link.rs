//! Owner dispatch, request matching and lifecycle for one channel.
use crate::{
    AltNotice, Error, Fault, Invalid, Notifications, Result, Wait,
    events::exact,
    pending::{Expect, Pending},
    props::Property,
    wire::{Frame, HEADER, Header, MAX_LOG_MESSAGE, MAX_MESSAGE, kind, op, owner, word},
};
use hw::{Bound, Diag, Kind, Sleep, error::BusError, lifecycle::enter, time::ms, wait::Paced};
use ipc::Packet;

/// Response limits. The poll interval paces looks at the receive queue.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Transmit space. Linux retries five times 10 ms apart.
    pub send: Bound,
    /// Property and notification setup, BC_WAIT_TIME_MS.
    pub property: Bound,
    /// Telemetry, PPS and UFCS buffers.
    pub buffer: Bound,
    /// UCSI mailbox access.
    pub ucsi: Bound,
    /// Alternate mode acknowledgement.
    pub altmode: Bound,
    /// ADC conversion.
    pub adc: Bound,
    /// Log read.
    pub log: Bound,
    /// UFCS handshake after it was started.
    pub handshake: Bound,
    /// UFCS objects after the handshake.
    pub offers: Bound,
    /// UFCS ready for the next setpoint.
    pub ready: Bound,
    /// UFCS state machine stop.
    pub exit: Bound,
    /// Late reply to an earlier request that ended without one. This is
    /// not a vendor value. The vendor driver does not wait.
    pub late: Bound,
}
impl Timeouts {
    /// Values of `qti_pmic_glink.c`, `oplus_hal_adsp.c`, `ucsi_glink.c`,
    /// `altmode-glink.c`, `glink-adc.c` and `charger-ulog-glink.c`.
    pub const LINUX: Self = Self {
        send: Bound::new(ms(50), ms(10)),
        property: Bound::new(ms(2500), ms(1)),
        buffer: Bound::new(ms(500), ms(1)),
        ucsi: Bound::new(ms(5000), ms(1)),
        altmode: Bound::new(ms(1000), ms(1)),
        adc: Bound::new(ms(1000), ms(1)),
        log: Bound::new(ms(1000), ms(1)),
        handshake: Bound::new(ms(120), ms(10)),
        offers: Bound::new(ms(120), ms(10)),
        ready: Bound::new(ms(740), ms(20)),
        exit: Bound::new(ms(600), ms(20)),
        late: Bound::new(ms(200), ms(1)),
    };
}
/// Which firmware channel the controller owns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// `PMIC_RTR_*_APPS`: battery manager, UCSI, alternate modes.
    Router,
    /// `PMIC_LOGS_*_APPS`: charger log and ADC.
    Logs,
}
/// Channel state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Storage attached.
    Attached,
    /// Channel open.
    Online,
    /// Detached by the caller.
    Stopped,
    /// Remote processor or channel lost.
    Failed,
}
hw::staged! {
    State{Attached=>Attached,Online=>Running,Stopped=>Stopped,Failed=>Failed,}
}
/// One receive attempt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// Queue empty.
    Idle,
    /// A notification was latched.
    Event,
    /// Message consumed without effect.
    Dropped,
    /// The awaited response.
    Reply,
}
/// Type-C ports with latched alternate mode notices.
pub const PORTS: usize = 4;
/// Distinct requests that can be owed a reply.
const OWED: usize = 16;
/// Receive attempts that clear old traffic before a request.
const DRAIN: usize = 64;

/// Single receive owner of one PMIC GLINK channel.
#[derive(Debug)]
pub struct Controller<'a> {
    role: Role,
    pub(crate) timeouts: Timeouts,
    rx: &'a mut [u8],
    state: State,
    boot: ipc::Binding,
    expect: Option<Expect>,
    pending: Pending<OWED>,
    /// Channel generation that `pending` belongs to.
    owed_by: Option<u64>,
    pub(crate) events: Notifications,
    pub(crate) ucsi_event: bool,
    pub(crate) ucsi_version: Option<ucsi::Version>,
    pub(crate) alt: [Option<AltNotice>; PORTS],
}
impl<'a> Controller<'a> {
    /// Attach receive storage. [`MAX_MESSAGE`] bytes suffice for the
    /// router channel and [`MAX_LOG_MESSAGE`] for the logs channel.
    pub fn new(role: Role, timeouts: Timeouts, rx: &'a mut [u8]) -> Result<Self> {
        let need = match role {
            Role::Router => MAX_MESSAGE,
            Role::Logs => MAX_LOG_MESSAGE,
        };
        if rx.len() < need {
            return Err(Invalid::Storage.into());
        }
        Ok(Self {
            role,
            timeouts,
            rx,
            state: State::Attached,
            boot: ipc::Binding::new(),
            expect: None,
            pending: Pending::new(),
            owed_by: None,
            events: Notifications::new(),
            ucsi_event: false,
            ucsi_version: None,
            alt: [None; PORTS],
        })
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Channel role.
    pub const fn role(&self) -> Role {
        self.role
    }
    /// Latched battery manager notifications. Take them as they are served.
    pub const fn events(&mut self) -> &mut Notifications {
        &mut self.events
    }
    /// Whether a UCSI notification waits for the policy manager.
    pub const fn ucsi_pending(&self) -> bool {
        self.ucsi_event
    }
    /// Take the newest alternate mode notice of a port. Acknowledge it
    /// with [`Client::ack_altmode`] whether or not it was used.
    pub fn take_altmode(&mut self, port: u8) -> Result<Option<AltNotice>> {
        self.alt
            .get_mut(usize::from(port))
            .map(Option::take)
            .ok_or(Error::Invalid(Invalid::Port(port)))
    }
    /// A request that ended without its reply is owed one.
    fn abandon(&mut self) {
        if let Some(e) = self.expect.take() {
            self.pending.note(e);
        }
    }
    /// Owed replies stay, because a restart by the caller does not empty
    /// the channel. Only a new generation does.
    fn clear(&mut self) {
        self.abandon();
        self.boot.reset();
        self.events = Notifications::new();
        self.ucsi_event = false;
        self.ucsi_version = None;
        self.alt = [None; PORTS];
    }
    /// The channel is open and announced.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Online {
            return Err(Invalid::State.into());
        }
        self.clear();
        enter(h, &mut self.state, State::Online);
        Ok(())
    }
    /// Stop using the channel. End any fast charge session first.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.check()?;
        self.clear();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// The remote processor or channel went away. Firmware state is
    /// unknown: treat every charging path as uncontrolled until the
    /// embedding cut its input. Linux `pmic_glink_state_notify_clients`.
    pub fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        // Without generations this call is the only sign of a restart.
        let unnumbered = self.boot.bound() && self.boot.generation().is_none();
        self.clear();
        if unnumbered {
            self.pending = Pending::new();
        }
        enter(h, &mut self.state, State::Failed);
    }
    fn check(&self) -> Result<()> {
        match self.state {
            State::Online => Ok(()),
            State::Failed => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    fn transport<H: Diag + ?Sized>(&mut self, h: &H, e: impl BusError) -> Error {
        match e.bus_kind() {
            Kind::Gone => {
                self.lost(h);
                Error::Gone
            }
            k => Fault::Transport(k).into(),
        }
    }
    fn notice(&mut self, head: Header, body: &[u8]) -> Result<bool> {
        match (self.role, head.owner, head.opcode) {
            (Role::Router, owner::BATTERY, op::NOTIFY) => {
                let n = word(exact(body, 4)?, 0).unwrap_or(0);
                self.events
                    .insert(u8::try_from(n).map_err(|_| Error::Device(Fault::Response))?);
            }
            (Role::Router, owner::UCSI, op::UCSI_NOTIFY) => {
                exact(body, 12)?;
                self.ucsi_event = true;
            }
            (Role::Router, owner::ALTMODE, opcode) if opcode & 0xffff == op::ALTMODE_NOTIFY => {
                let mut payload = [0; 16];
                payload.copy_from_slice(&exact(body, 20)?[..16]);
                let svid = (opcode >> 16) as u16;
                let slot = self
                    .alt
                    .get_mut(usize::from(payload[0]))
                    .ok_or(Error::Invalid(Invalid::Port(payload[0])))?;
                // An unserved hot plug interrupt must survive the next notice.
                if let Some(old) = slot
                    && old.svid == svid
                    && old.irq()
                    && old.hpd()
                {
                    payload[8] |= 0x80;
                }
                *slot = Some(AltNotice { svid, payload });
            }
            _ => return Ok(false),
        }
        Ok(true)
    }
    fn classify(&mut self, len: usize) -> Result<Step> {
        // The message is copied out only for the small notifications.
        let mut small = [0; HEADER + 20];
        let n = len.min(small.len());
        small[..n].copy_from_slice(self.rx.get(..n).ok_or(Error::Device(Fault::Response))?);
        let (head, body) = Header::parse(&small[..n]).ok_or(Error::Device(Fault::Response))?;
        if len <= small.len() && self.notice(head, body)? {
            return Ok(Step::Event);
        }
        let first = word(body, 0);
        // Old replies come first. The last one completes the request.
        if self.pending.settle(head.owner, head.opcode, first) {
            return Ok(Step::Dropped);
        }
        if self
            .expect
            .is_some_and(|e| e.matches(head.owner, head.opcode, first))
        {
            return Ok(Step::Reply);
        }
        Err(Fault::Response.into())
    }
    fn receive<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        link: &mut P,
    ) -> Result<(Step, usize)> {
        self.check()?;
        if !self.boot.bind(link.generation()) {
            self.lost(h);
            return Err(Error::Gone);
        }
        if self.owed_by != link.generation() {
            self.owed_by = link.generation();
            self.pending = Pending::new();
        }
        let Some(len) = link.try_recv(self.rx).map_err(|e| self.transport(h, e))? else {
            return Ok((Step::Idle, 0));
        };
        match self.classify(len) {
            Ok(step) => Ok((step, len)),
            Err(e) => {
                // linux: pmic_glink_rpmsg_callback drops messages without a client
                hw::ignore(h, Wait::Unexpected, Err::<(), _>(e));
                Ok((Step::Dropped, 0))
            }
        }
    }
    /// Serve at most one received message. A response without a request
    /// is dropped.
    pub fn pump<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        link: &mut P,
    ) -> Result<Step> {
        self.abandon();
        self.receive(h, link).map(|(step, _)| step)
    }
    /// Lease the channel for requests.
    pub fn client<'c, P: Packet + ?Sized>(&'c mut self, link: &'c mut P) -> Client<'c, 'a, P> {
        Client { c: self, link }
    }
}
/// Temporary owner of the channel. A reply that is still owed after a
/// timeout or a dropped future blocks the same request with
/// [`Fault::Unsynchronised`] until it arrives or the channel restarts.
#[derive(Debug)]
pub struct Client<'c, 'a, P: ?Sized> {
    pub(crate) c: &'c mut Controller<'a>,
    link: &'c mut P,
}
impl<P: Packet + ?Sized> Client<'_, '_, P> {
    /// Latched battery manager notifications.
    pub const fn events(&mut self) -> &mut Notifications {
        &mut self.c.events
    }
    pub(crate) const fn timeouts(&self) -> Timeouts {
        self.c.timeouts
    }
    pub(crate) fn require(&self, role: Role) -> Result<()> {
        self.c.check()?;
        if self.c.role != role {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    /// Latch everything received so far.
    pub fn poll<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        for _ in 0..DRAIN {
            if self.c.pump(h, self.link)? == Step::Idle {
                break;
            }
        }
        Ok(())
    }
    /// Send one message and wait for the response of the same operation.
    /// Return the response without its header. Nothing is sent while an
    /// earlier reply to the same request is owed.
    pub(crate) async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        frame: &[u8],
        key: Option<u32>,
        what: Wait,
        bound: Bound,
    ) -> Result<&[u8]> {
        self.exchange(h, frame, key, what, bound, false).await
    }
    /// With `force` send at once and then wait for every owed reply too.
    /// Only requests that remove power may do that.
    async fn exchange<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        frame: &[u8],
        key: Option<u32>,
        what: Wait,
        bound: Bound,
        force: bool,
    ) -> Result<&[u8]> {
        let (head, _) = Header::parse(frame).ok_or(Error::Invalid(Invalid::State))?;
        let e = Expect {
            owner: head.owner,
            opcode: head.opcode,
            key,
        };
        self.poll(h)?;
        if !force {
            self.synchronise(h, e).await?;
        }
        let mut wait = Paced::start(h, Wait::Send, self.c.timeouts.send);
        while !self
            .link
            .try_send(frame)
            .map_err(|e| self.c.transport(h, e))?
        {
            wait.not_yet_unread().await?;
        }
        wait.ready(());
        self.c.expect = Some(e);
        let mut wait = Paced::start(h, what, bound);
        let len = loop {
            match self.c.receive(h, self.link)? {
                (Step::Reply, len) => break wait.ready(len),
                (Step::Idle, _) => wait.not_yet_unread().await?,
                _ if wait.expired() => wait.not_yet_unread().await?,
                _ => (),
            }
        };
        self.c.expect = None;
        self.c
            .rx
            .get(HEADER..len)
            .ok_or(Error::Device(Fault::Response))
    }
    /// Give an owed reply a short time to arrive.
    async fn synchronise<H: Sleep + Diag + ?Sized>(&mut self, h: &H, e: Expect) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Late, self.c.timeouts.late);
        while self.c.pending.owes(e) {
            if self.c.receive(h, self.link)?.0 == Step::Idle || wait.expired() {
                wait.not_yet_unread()
                    .await
                    .map_err(|_| Error::Device(Fault::Unsynchronised))?;
            }
        }
        wait.ready(Ok(()))
    }
    /// A write of this property may still take effect.
    pub(crate) fn unsettled(&mut self, p: Property) -> bool {
        // The write that just timed out is not in the table yet.
        self.c.abandon();
        self.c.pending.owes(Expect {
            owner: owner::BATTERY,
            opcode: p.set.put(),
            key: Some(p.id),
        })
    }
    pub(crate) async fn property<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        opcode: u32,
        id: u32,
        value: u32,
        force: bool,
    ) -> Result<u32> {
        self.require(Role::Router)?;
        let f = Frame::<24>::words(Header::request(owner::BATTERY, opcode), &[0, id, value]);
        let bound = self.c.timeouts.property;
        let b = self
            .exchange(h, f.bytes(), Some(id), Wait::Property, bound, force)
            .await?;
        let b = exact(b, 12)?;
        match (word(b, 1), word(b, 2)) {
            (Some(v), Some(0)) => Ok(v),
            (_, Some(code)) => Err(Fault::Status(code).into()),
            _ => Err(Fault::Response.into()),
        }
    }
    /// Read a property as the raw firmware word.
    pub async fn get<H: Sleep + Diag + ?Sized>(&mut self, h: &H, p: Property) -> Result<u32> {
        self.property(h, p.set.get(), p.id, 0, false).await
    }
    pub(crate) async fn put<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: Property,
        value: u32,
    ) -> Result<()> {
        self.property(h, p.set.put(), p.id, value, false)
            .await
            .map(|_| ())
    }
    /// Write a value that removes power. It is sent even while an earlier
    /// reply is owed, and succeeds only when every reply has arrived.
    pub(crate) async fn put_off<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: Property,
        value: u32,
    ) -> Result<()> {
        self.property(h, p.set.put(), p.id, value, true)
            .await
            .map(|_| ())
    }
    /// Write a property that cannot change a power path. Others return
    /// [`Invalid::Guarded`].
    pub async fn write_hint<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: Property,
        value: u32,
    ) -> Result<()> {
        if !p.is_hint() {
            return Err(Invalid::Guarded(p.id).into());
        }
        self.put(h, p, value).await
    }
    /// Subscribe to battery manager notifications. Repeat after every start.
    pub async fn enable_notifications<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.require(Role::Router)?;
        let head = Header {
            owner: owner::BATTERY,
            kind: kind::NOTIFY,
            opcode: op::SET_NOTIFY,
        };
        let f = Frame::<28>::new(head);
        let bound = self.c.timeouts.property;
        self.request(h, f.bytes(), None, Wait::Property, bound)
            .await
            .map(|_| ())
    }
}
