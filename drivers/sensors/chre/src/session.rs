//! Optional endpoint session state. The caller assigns unique IDs and
//! supplies service descriptors and endpoint authorization.
use crate::{
    Binding, Code, Controller, Error, Fault, Key, Message, Notice, Result,
    error::{BUSY, SESSION},
    wire::{EndpointId, OpenSession, Reason, SessionClosed, SessionMessage},
};
use hw::{Diag, Sleep};
use ipc::Packet;

/// Progress of an endpoint session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Host preparing an outgoing request.
    New,
    /// Host awaits an opening response, including after cancellation.
    Opening,
    /// Peer offered this session and awaits acceptance or rejection.
    Offered,
    /// Session accepts messages in either direction.
    Open,
    /// Peer or host closed or rejected this session.
    Closed(Reason),
}

/// Identity and state for one endpoint pair.
#[derive(Debug)]
#[must_use]
pub struct Session {
    id: u16,
    local: EndpointId,
    remote: EndpointId,
    state: State,
    binding: Option<Binding>,
}
impl Session {
    /// Prepare an outgoing session.
    pub const fn new(id: u16, local: EndpointId, remote: EndpointId) -> Self {
        Self {
            id,
            local,
            remote,
            state: State::New,
            binding: None,
        }
    }
    /// Retain the endpoint identities of an incoming request. Check the
    /// borrowed descriptor and local policy before accepting.
    /// Use the connection identity captured before polling the offer.
    pub const fn offered(binding: Binding, request: OpenSession<'_>) -> Self {
        Self {
            id: request.id,
            local: request.to,
            remote: request.from,
            state: State::Offered,
            binding: Some(binding),
        }
    }
    /// Hub-visible session number.
    pub const fn id(&self) -> u16 {
        self.id
    }
    /// Local endpoint.
    pub const fn local(&self) -> EndpointId {
        self.local
    }
    /// Peer endpoint.
    pub const fn remote(&self) -> EndpointId {
        self.remote
    }
    /// Session status.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Whether this session still belongs to the live controller.
    pub fn current(&self, c: &Controller<'_>) -> bool {
        self.binding.is_some() && self.binding == c.binding()
    }
    /// Begin an outbound session. A failure before encoding retains New.
    pub fn begin<H: Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        h: &H,
        descriptor: &[u8],
    ) -> Result<()> {
        if self.state != State::New {
            return Err(SESSION);
        }
        c.begin(
            h,
            Message::OpenSession(OpenSession {
                id: self.id,
                from: self.local,
                to: self.remote,
                descriptor,
            }),
        )?;
        self.binding = c.binding();
        self.state = State::Opening;
        Ok(())
    }
    /// Cancel an open before its first publication and restore the
    /// session to New. After publication resume with [`Self::finish`].
    pub fn cancel_unsent<H: Diag + ?Sized>(&mut self, c: &mut Controller<'_>, h: &H) -> Result<()> {
        if !self.current(c)
            || self.state != State::Opening
            || c.pending() != Some(Key::Open(self.id))
        {
            return Err(SESSION);
        }
        c.cancel_unsent(h)?;
        self.binding = None;
        self.state = State::New;
        Ok(())
    }
    /// Wait for a previously submitted session request. A rejected request
    /// records the reason and returns a session error.
    pub async fn finish<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        p: &mut P,
        h: &H,
        notice: &mut impl FnMut(Notice<'_>) -> Code,
    ) -> Result<()> {
        if !self.current(c)
            || self.state != State::Opening
            || c.pending() != Some(Key::Open(self.id))
        {
            return Err(SESSION);
        }
        let binding = c.binding().ok_or(SESSION)?;
        let reply = c.finish(p, h, notice).await?;
        if !self.observe(binding, reply) {
            return Err(SESSION);
        }
        if let State::Closed(reason) = self.state {
            return Err(Error::Device(Fault::Session(reason.0)));
        }
        Ok(())
    }
    /// Apply a matching open or close indication, including peer closure
    /// while a status is pending. Other session IDs leave state intact.
    pub fn observe(&mut self, binding: Binding, message: Message<'_>) -> bool {
        if self.binding != Some(binding) {
            return false;
        }
        match message {
            Message::SessionOpened(id) if id == self.id && self.state == State::Opening => {
                self.state = State::Open;
            }
            Message::SessionClosed(r)
                if r.id == self.id
                    && matches!(self.state, State::Opening | State::Open | State::Offered) =>
            {
                self.state = State::Closed(r.reason);
            }
            _ => return false,
        }
        true
    }
    /// Accept a peer offer. On backpressure the session remains offered.
    pub fn try_accept<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        p: &mut P,
        h: &H,
    ) -> Result<bool> {
        if !self.current(c) || self.state != State::Offered {
            return Err(SESSION);
        }
        if !c.try_notify(p, h, Message::SessionOpened(self.id))? {
            return Ok(false);
        }
        self.state = State::Open;
        Ok(true)
    }
    /// Construct a data message for this session. A sequence requests
    /// reliable delivery and a corresponding session delivery status.
    pub fn message<'a>(
        &self,
        c: &Controller<'_>,
        kind: u32,
        permissions: u32,
        data: &'a [u8],
        sequence: Option<u32>,
    ) -> Result<Message<'a>> {
        if !self.current(c) || self.state != State::Open {
            return Err(SESSION);
        }
        Ok(Message::SessionMessage(SessionMessage {
            id: self.id,
            kind,
            permissions,
            data,
            flags: if sequence.is_some() {
                SessionMessage::ACK
            } else {
                0
            },
            sequence: sequence.unwrap_or_default(),
        }))
    }
    /// Close an open session or reject a peer offer. Finish any pending
    /// reliable delivery on this session first.
    pub fn try_close<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        p: &mut P,
        h: &H,
        reason: Reason,
    ) -> Result<bool> {
        if !self.current(c) || !matches!(self.state, State::Open | State::Offered) {
            return Err(SESSION);
        }
        if matches!(c.pending(),Some(Key::Session(id,_)) if id==self.id) {
            return Err(BUSY);
        }
        if !c.try_notify(
            p,
            h,
            Message::SessionClosed(SessionClosed {
                id: self.id,
                reason,
            }),
        )? {
            return Ok(false);
        }
        self.state = State::Closed(reason);
        Ok(true)
    }
    /// Mark the session closed after a confirmed hub reset.
    pub fn after_reset(&mut self) {
        self.binding = None;
        self.state = State::Closed(Reason::RESET);
    }
}
