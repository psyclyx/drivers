//! APR request publication, cancellation, event dispatch and reply matching.
use crate::{
    Command, Controller, Error, Fault, Read, Result, Session, State, Ticket, Wait,
    command::{Effect, Pending},
    error::{STATE, envelope, payload, transport},
};
use apr::{Kind, Packet, Reply as Message, domain, service};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, wait::Paced};
use ipc::Packet as Link;
use q6::{
    Parameter, Reply, Service,
    lsm::{Detection, Event as Notice, Status, opcode},
    memory::Handle,
};
/// Inline notifications including completed reads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event<'a> {
    /// Detection engine output.
    Detection(Session, Detection<'a>),
    /// Stream status bytes.
    Status(Session, &'a [u8]),
    /// A completed or explicitly rejected capture.
    Read(Session, Ticket, Read),
    /// Successful GET response, borrowed until the callback returns.
    Parameter(Session, Parameter<'a>),
}

/// Confirmed control operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Completion {
    /// Basic success.
    Done,
    /// A newly registered memory region.
    Mapped(Handle),
    /// Number of parameter bytes passed to the event callback.
    Parameter(usize),
}

/// One receive attempt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// No packet available.
    Empty,
    /// Intermediate or unrelated packet.
    Progress,
    /// Notification handled.
    Event,
    /// Command acknowledged.
    Complete(Completion),
}

/// Temporary binding between controller, APR port and event consumer.
pub struct Client<'b, 'a, D, P: ?Sized, E> {
    pub(crate) c: &'b mut Controller<'a, D>,
    pub(crate) port: &'b mut P,
    pub(crate) events: E,
}
impl<D: DmaBuffer, P: Link + ?Sized, E: FnMut(Event<'_>)> Client<'_, '_, D, P, E> {
    /// Inspect acknowledged state and read completed audio.
    pub fn controller(&self) -> &Controller<'_, D> {
        self.c
    }
    /// Verify this transport boot before accessing a model or completed read.
    pub fn checked<H: Diag + ?Sized>(&mut self, h: &H) -> Result<&Controller<'_, D>> {
        if self.c.state() != crate::State::Running {
            return Err(STATE);
        }
        self.c.verify(h, self.port.generation())?;
        Ok(self.c)
    }
    /// Validate a command against current state and available packet space.
    /// The scratch area can be overwritten.
    pub fn validate(&mut self, s: Session, command: Command<'_>) -> Result<()> {
        self.c.encode(s, command).map(|_| ())
    }
    /// Try to publish one control request. An explicit `false` leaves the
    /// controller unchanged. An uncertain send pins the affected resources
    /// until remote reset.
    pub fn try_submit<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        s: Session,
        cmd: Command<'_>,
    ) -> Result<bool> {
        let c = &mut *self.c;
        c.verify(h, self.port.generation())?;
        let (n, seq, pending) = c.encode(s, cmd)?;
        if let Effect::Map(i) = pending.effect {
            let data = &c.windows[i].data;
            data.sync_for_device(0, data.len());
        }
        if matches!(
            cmd,
            Command::Map(_) | Command::Topologies(_) | Command::External(_) | Command::Register(_)
        ) {
            h.fence(Fence::DmaWrite);
        }
        let sent = self.port.try_send(&c.scratch[..n]);
        if matches!(sent, Ok(false)) {
            if let Effect::Map(i) = pending.effect {
                c.windows[i].sync(h);
            }
            return Ok(false);
        }
        if let Effect::Map(i) = pending.effect {
            c.windows[i].sent(s);
        }
        c.next = seq.wrapping_add(1);
        c.pending = Some(pending);
        if let Err(e) = sent {
            c.lost(h);
            return Err(transport(e));
        }
        Ok(true)
    }
    /// Receive one APR packet. Ignore stale tokens and unrelated traffic.
    /// Explicit remote rejections leave confirmed state intact. Transport or
    /// protocol failures require [`Controller::after_reset`].
    pub fn step<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Step> {
        if self.c.state != State::Running {
            return Err(STATE);
        }
        self.c.verify(h, self.port.generation())?;
        let result = self.receive(h);
        if let Err(e) = result
            && !matches!(e, Error::Device(Fault::Status(_)))
        {
            self.c.lost(h);
        }
        result
    }
    fn receive<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Step> {
        let c = &mut *self.c;
        let Some(n) = self.port.try_recv(c.scratch).map_err(transport)? else {
            return Ok(Step::Empty);
        };
        let bytes = c.scratch.get(..n).ok_or(Error::Device(Fault::Length))?;
        let packet = Packet::parse(bytes).map_err(envelope)?;
        let hdr = packet.header;
        if hdr.source.domain != domain::ADSP || hdr.destination.domain != domain::APPS {
            return Ok(Step::Progress);
        }
        if hdr.opcode == apr::RESET_EVENTS {
            return Err(Error::Device(Fault::Reset));
        }
        if hdr.source.service != service::LSM || hdr.destination.service != service::LSM {
            return Ok(Step::Progress);
        }
        if let Ok(s) = Session::from_port(hdr.destination.port)
            && hdr.source.port == s.port()
        {
            if let Some(loan) = c.matching(s, hdr.token) {
                let result = if hdr.opcode == opcode::READ_DONE
                    && matches!(hdr.kind, Kind::Event | Kind::Response)
                {
                    Some(Ok(
                        q6::lsm::ReadDone::parse(packet.payload).map_err(payload)?
                    ))
                } else if let Some(Message::Result(code)) =
                    packet.reply_to(loan.header).map_err(envelope)?
                    && code != 0
                {
                    Some(Err(code))
                } else {
                    None
                };
                if let Some(result) = result {
                    let read = c.complete_read(h, loan, result)?;
                    (self.events)(Event::Read(s, loan.ticket, read));
                    return Ok(Step::Event);
                }
            }
            if hdr.kind == Kind::Event {
                let stream = c.stream(s);
                if !stream.open() || hdr.opcode == opcode::READ_DONE {
                    return Ok(Step::Progress);
                }
                match Notice::parse(hdr.opcode, packet.payload).map_err(payload)? {
                    Some(Notice::Detection(d)) => {
                        (self.events)(Event::Detection(s, d));
                        let starting = c
                            .pending
                            .is_some_and(|p| p.session == s && p.effect == Effect::Start);
                        if d.status == Status::Detected
                            && stream.lookahead()
                            && (stream.active || starting)
                        {
                            c.stream_mut(s).buffering = true;
                        }
                    }
                    Some(Notice::Status(data)) => (self.events)(Event::Status(s, data)),
                    _ => return Ok(Step::Progress),
                }
                return Ok(Step::Event);
            }
        }
        let Some(p) = c.pending else {
            return Ok(Step::Progress);
        };
        match completion(packet, p, &mut self.events)? {
            None => Ok(Step::Progress),
            Some(Ok(result)) => {
                c.commit(h, p, result)?;
                Ok(Step::Complete(result))
            }
            Some(Err(code)) => {
                c.reject(h, p);
                Err(Error::Device(Fault::Status(code)))
            }
        }
    }
    /// Finish a previously published control request. A timeout leaves it
    /// resumable, including when the command originated in a helper.
    pub async fn finish<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Completion> {
        let hdr = self.c.pending().ok_or(STATE)?;
        let mut wait = Paced::start(h, Wait::Reply, self.c.config.timeouts.reply);
        loop {
            for _ in 0..self.c.config.batch {
                match self.step(h)? {
                    Step::Complete(result) => return wait.ready(Ok(result)),
                    Step::Progress | Step::Event => {}
                    Step::Empty => break,
                }
            }
            wait.not_yet(hdr.opcode).await?;
        }
    }
    /// Submit and complete a control request.
    pub async fn execute<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        s: Session,
        cmd: Command<'_>,
    ) -> Result<Completion> {
        let mut wait = Paced::start(h, Wait::Space, self.c.config.timeouts.space);
        loop {
            if self.try_submit(h, s, cmd)? {
                break wait.ready(());
            }
            wait.not_yet(u32::from(s.id())).await?;
        }
        self.finish(h).await
    }
}
fn completion(
    pkt: Packet<'_>,
    p: Pending,
    events: &mut impl FnMut(Event<'_>),
) -> Result<Option<core::result::Result<Completion, u32>>> {
    let msg = pkt.reply_to(p.header).map_err(envelope)?;
    let value = match msg {
        None | Some(Message::Accepted) => return Ok(None),
        Some(Message::Result(0)) => {
            if p.reply == Reply::Basic {
                Completion::Done
            } else {
                return Ok(None);
            }
        }
        Some(Message::Result(code)) => return Ok(Some(Err(code))),
        Some(Message::Service {
            opcode,
            payload: body,
        }) => {
            if p.reply != Reply::Service(opcode) {
                return Ok(None);
            }
            match p.effect {
                Effect::Map(_) => {
                    Completion::Mapped(Handle::parse(Service::Lsm, body).map_err(payload)?)
                }
                Effect::Get(get) => match get.response(body).map_err(payload)? {
                    Ok(data) => {
                        events(Event::Parameter(p.session, Parameter { id: get.id, data }));
                        Completion::Parameter(data.len())
                    }
                    Err(code) => return Ok(Some(Err(code))),
                },
                _ => return Ok(None),
            }
        }
    };
    Ok(Some(Ok(value)))
}

#[cfg(kani)]
#[kani::proof]
fn map_reply_requires_matching_session_and_token() {
    let session = Session::new(3).unwrap();
    let hdr = apr::Header::adsp(service::LSM, 0, 3, kani::any(), opcode::MAP);
    let pending = Pending {
        session,
        header: hdr,
        reply: Reply::Service(opcode::MAPPED),
        effect: Effect::Map(0),
    };
    let mut header = hdr.response(opcode::MAPPED);
    header.source.port = kani::any();
    header.token = kani::any();
    let value: u32 = kani::any();
    let body = value.to_le_bytes();
    let packet = Packet {
        header,
        version: 0,
        extension: &[],
        payload: &body,
    };
    let result = completion(packet, pending, &mut |_| {});
    if header.source.port != 3 || header.token != hdr.token {
        assert_eq!(result, Ok(None));
    } else if value == 0 {
        assert!(result.is_err());
    } else {
        let handle = Handle::new(Service::Lsm, value).unwrap();
        assert_eq!(result, Ok(Some(Ok(Completion::Mapped(handle)))));
    }
}
