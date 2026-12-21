//! Split-phase and paced service transport.
//! linux: voice_apr_register and qdsp_{mvm,cvs,cvp}_callback.
use crate::{
    Controller, Error, Fault, Result, State, Wait,
    error::{IDENTITY, STATE, envelope, header, payload, request, transport},
    session::{Effect, Pending},
};
use apr::{Header, Kind, Packet, Reply as Message, domain};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, lifecycle, wait::Paced};
use ipc::Packet as Link;
use q6::voice::{Command, Event, Focus, Reply, Service, Signal, Version};
/// Confirmed command result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Completion {
    /// Simple success.
    Done,
    /// CVD revision.
    Version(Version),
    /// New session port.
    Opened(u16),
    /// New MVM memory handle.
    Mapped(u32),
    /// Current focus configuration.
    Focus(Focus),
}

/// Result of one receive attempt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// No packet available.
    Empty,
    /// Stale message or nonfinal acknowledgement.
    Progress,
    /// Dispatched an asynchronous event.
    Event,
    /// Command completed.
    Complete(Completion),
}

/// Temporary borrowing of a session, transport and event consumer.
pub struct Client<'b, 'a, D, P: ?Sized, E> {
    pub(crate) c: &'b mut Controller<'a, D>,
    pub(crate) port: &'b mut P,
    pub(crate) events: E,
}
impl<D: DmaBuffer, P: Link + ?Sized, E: FnMut(Event<'_>)> Client<'_, '_, D, P, E> {
    /// Controller observations while the lease is active.
    pub fn controller(&self) -> &Controller<'_, D> {
        self.c
    }
    /// Probe CVD or activate the explicitly configured interface version.
    /// A cancelled probe can be resumed with [`Self::finish`] after submission.
    pub async fn start<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Version> {
        self.c.idle()?;
        if !matches!(
            self.c.state,
            State::Attached | State::Stopped | State::Starting
        ) {
            return Err(STATE);
        }
        self.c.verify(h, self.port.generation())?;
        if self.c.state != State::Starting {
            lifecycle::enter(h, &mut self.c.state, State::Starting);
        }
        if let Some(v) = self.c.config.version {
            self.c.commit(h, Effect::Version, Completion::Version(v))?;
        } else {
            self.execute(h, Command::Version).await?;
        }
        Ok(self.c.session.version)
    }
    /// Issue a single nonblocking request. False means no publication.
    /// A successful send remains visible in [`Controller::pending`] until
    /// completion, even if the async wrapper is dropped.
    pub fn try_submit<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: Command<'_>,
    ) -> Result<bool> {
        let c = &mut *self.c;
        c.idle()?;
        if c.state != State::Running
            && !(c.state == State::Starting && matches!(cmd, Command::Version))
        {
            return Err(STATE);
        }
        c.verify(h, self.port.generation())?;
        let route = cmd.route();
        let target = if route.reply.session() {
            c.session
                .handle(route.service)
                .ok_or(crate::error::CONNECT)?
        } else {
            0
        };
        let hdr = Header::adsp(route.service as u8, c.port, target, c.next, route.opcode);
        let size = cmd.write(&mut c.scratch[apr::HEADER..]).map_err(request)?;
        let n = hdr.write(c.scratch, size).map_err(header)?;
        let effect = c.effect(cmd)?;
        if let Effect::Source(a) = effect {
            let w = &c.windows[c.index(a.handle)?];
            w.data.sync_for_device(
                (a.data.address - w.region().address) as usize,
                a.data.bytes as usize,
            );
        }
        if matches!(
            effect,
            Effect::Source(_)
                | Effect::Map(_)
                | Effect::Exchange(_)
                | Effect::Pcm(Some(_))
                | Effect::Register(_, Some(_))
        ) || matches!(cmd, Command::Set(_, _, q6::voice::Property::External(_)))
        {
            h.fence(Fence::DmaWrite);
        }
        let sent = self.port.try_send(&c.scratch[..n]);
        if matches!(sent, Ok(false)) {
            if let Effect::Map(i) = effect {
                c.table_done(h);
                c.windows[i].sync(h);
            }
            return Ok(false);
        }
        if let Effect::Map(i) = effect {
            c.windows[i].sent();
        }
        if let Effect::Source(_) = effect {
            c.data.activity = None;
        }
        c.pending = Some(Pending {
            header: hdr,
            reply: route.reply,
            effect,
        });
        c.next = c.next.wrapping_add(1).max(1);
        if let Err(e) = sent {
            c.lost(h);
            return Err(transport(e));
        }
        Ok(true)
    }
    /// Poll one packet. Explicit firmware rejections leave the channel
    /// usable with its earlier resources. Link and protocol faults require
    /// the reset path.
    pub fn step<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Step> {
        if !matches!(self.c.state, State::Running | State::Starting) {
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
        let pkt = Packet::parse(bytes).map_err(envelope)?;
        let hdr = pkt.header;
        if hdr.source.domain != domain::ADSP || hdr.destination.domain != domain::APPS {
            return Ok(Step::Progress);
        }
        if hdr.opcode == apr::RESET_EVENTS {
            return Err(Error::Device(Fault::Reset));
        }
        if hdr.destination.port != c.port || hdr.destination.service != hdr.source.service {
            return Ok(Step::Progress);
        }
        if hdr.kind == Kind::Event {
            let Ok(svc) = Service::parse(hdr.source.service) else {
                return Ok(Step::Progress);
            };
            if c.session.handle(svc) != Some(hdr.source.port) {
                return Ok(Step::Progress);
            }
            let Some(event) = Event::parse(svc, hdr.opcode, pkt.payload).map_err(payload)? else {
                return Ok(Step::Progress);
            };
            c.data.notice(&c.session, event)?;
            (self.events)(event);
            return Ok(Step::Event);
        }
        let Some(pending) = c.pending else {
            return Ok(Step::Progress);
        };
        let Some(answer) = completion(pkt, pending, c.config.fallback)? else {
            return Ok(Step::Progress);
        };
        match answer {
            Ok(result) => {
                c.commit(h, pending.effect, result)?;
                Ok(Step::Complete(result))
            }
            Err(status) => {
                c.reject(h, pending.effect);
                Err(Error::Device(Fault::Status(status)))
            }
        }
    }
    /// Wait for the current request. A timeout preserves it. An external
    /// scheduler can instead drive [`Self::step`] with its own deadline.
    pub async fn finish<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Completion> {
        let header = self.c.pending().ok_or(STATE)?;
        let mut wait = Paced::start(h, Wait::Reply, self.c.config.timeouts.reply);
        loop {
            for _ in 0..self.c.config.batch {
                match self.step(h)? {
                    Step::Complete(result) => return wait.ready(Ok(result)),
                    Step::Empty => break,
                    Step::Event | Step::Progress => {}
                }
            }
            wait.not_yet(header.opcode).await?;
        }
    }
    /// Wait for space, publish one request and consume its final completion.
    pub async fn execute<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        cmd: Command<'_>,
    ) -> Result<Completion> {
        let mut wait = Paced::start(h, Wait::Space, self.c.config.timeouts.space);
        loop {
            if self.try_submit(h, cmd)? {
                break wait.ready(());
            }
            wait.not_yet(cmd.route().opcode).await?;
        }
        self.finish(h).await
    }
    pub(crate) fn signal<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        signal: Signal<'_>,
    ) -> Result<bool> {
        self.c.live()?;
        self.c.verify(h, self.port.generation())?;
        let (service, op) = signal.route();
        let target = self.c.session.handle(service).ok_or(STATE)?;
        let hdr = Header::adsp(service as u8, self.c.port, target, 0, op);
        let n = signal
            .write(&mut self.c.scratch[apr::HEADER..])
            .map_err(request)?;
        let n = hdr.write(self.c.scratch, n).map_err(header)?;
        if !matches!(signal, Signal::Decode(_)) {
            h.fence(Fence::DmaWrite);
        }
        self.port.try_send(&self.c.scratch[..n]).map_err(|e| {
            self.c.lost(h);
            transport(e)
        })
    }
}
fn completion(
    pkt: Packet<'_>,
    p: Pending,
    fallback: bool,
) -> Result<Option<core::result::Result<Completion, u32>>> {
    let mut expected = p.header;
    if p.reply == Reply::Created {
        expected.destination.port = pkt.header.source.port;
    }
    let answer = match pkt.reply_to(expected).map_err(envelope)? {
        None | Some(Message::Accepted) => return Ok(None),
        Some(Message::Result(status)) => match (status, p.reply) {
            (0, Reply::Basic) => Completion::Done,
            (0, Reply::Created) => {
                if pkt.header.source.port == 0 {
                    return Err(IDENTITY);
                }
                Completion::Opened(pkt.header.source.port)
            }
            (0, _) => return Ok(None),
            (apr::status::UNSUPPORTED | apr::status::NOT_IMPLEMENTED, Reply::Version)
                if fallback =>
            {
                Completion::Version(Version::Legacy)
            }
            _ => return Ok(Some(Err(status))),
        },
        Some(Message::Service {
            opcode,
            payload: body,
        }) => {
            if p.reply.opcode() != Some(opcode) {
                return Ok(None);
            }
            match p.reply {
                Reply::Mapped => {
                    let b = body
                        .first_chunk::<4>()
                        .ok_or(Error::Device(Fault::Length))?;
                    let handle = u32::from_le_bytes(*b);
                    if handle == 0 {
                        return Err(IDENTITY);
                    }
                    Completion::Mapped(handle)
                }
                Reply::Version => Completion::Version(Version::parse(body).map_err(payload)?),
                Reply::Focus => Completion::Focus(Focus::parse(body).map_err(payload)?),
                Reply::Created | Reply::Basic => return Ok(None),
            }
        }
    };
    Ok(Some(Ok(answer)))
}

#[cfg(kani)]
#[kani::proof]
fn dynamic_create_reply_requires_token_and_nonzero_handle() {
    let token: u32 = kani::any();
    let header = Header::adsp(apr::service::CVP, 5, 0, token, 0x0001_3169);
    let pending = Pending {
        header,
        reply: Reply::Created,
        effect: Effect::None,
    };
    let mut reply = header.response(apr::BASIC_RSP_RESULT);
    reply.token = kani::any();
    reply.source.port = kani::any();
    let mut body = [0; 8];
    body[..4].copy_from_slice(&header.opcode.to_le_bytes());
    let p = Packet {
        header: reply,
        version: 0,
        extension: &[],
        payload: &body,
    };
    let answer = completion(p, pending, false);
    if reply.token != token {
        assert_eq!(answer, Ok(None));
    } else if reply.source.port == 0 {
        assert_eq!(answer, Err(IDENTITY));
    } else {
        assert_eq!(answer, Ok(Some(Ok(Completion::Opened(reply.source.port)))));
    }
}
#[cfg(kani)]
#[kani::proof]
fn rejected_status_cannot_become_a_mapping() {
    let header = Header::adsp(apr::service::MVM, 2, 7, 1, 0x0001_1334);
    let pending = Pending {
        header,
        reply: Reply::Mapped,
        effect: Effect::Map(0),
    };
    let code: u32 = kani::any();
    let mut body = [0; 8];
    body[..4].copy_from_slice(&header.opcode.to_le_bytes());
    body[4..].copy_from_slice(&code.to_le_bytes());
    let p = Packet {
        header: header.response(apr::BASIC_RSP_RESULT),
        version: 0,
        extension: &[],
        payload: &body,
    };
    let answer = completion(p, pending, false).unwrap();
    if code == 0 {
        assert!(answer.is_none());
    } else {
        assert_eq!(answer, Some(Err(code)));
    }
}
