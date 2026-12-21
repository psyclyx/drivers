//! One ordered host session with reliable send and receive support.
use crate::{
    Capabilities, Config, Error, Fault, Key, Receipt, Result, Wait,
    delivery::{Incoming, Lookup, lookup},
    error::{BUSY, FRAGMENT, REQUEST, STATE, STORAGE, transport},
    exchange::{Pending, outgoing},
    image::Loader,
    wire::{Code, Envelope, Message, UNSPECIFIED_CLIENT},
};
use hw::{Clock, Diag, Sleep, lifecycle::enter, wait::Paced};
use ipc::Packet;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Buffers validated.
    Attached,
    /// Idle and receiving asynchronous traffic.
    Running,
    /// Holding an unpublished request.
    Sending,
    /// Matching responses and handling asynchronous messages.
    Waiting,
    /// Reply retained until collected.
    Replied,
    /// Dispatch stopped.
    Stopped,
    /// Transport failed.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Sending => Running,
        Waiting => Running,
        Replied => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Outcome of one bounded service step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// No traffic available.
    Idle,
    /// Pending host data and no transport space.
    Blocked,
    /// Published a request or retry.
    Sent,
    /// Consumed an inbound message.
    Received,
    /// Published a delivery status.
    Acknowledged,
    /// A correlated reply is available.
    Ready,
}

/// Asynchronous traffic and partial debug output.
#[derive(Clone, Copy, Debug)]
pub enum Notice<'a> {
    /// Inbound request, data or notification. For reliable data, the
    /// callback's return code is sent back to the peer.
    Incoming(Envelope<'a>),
    /// Debug output for the active host dump.
    Dump(&'a [u8]),
    /// An unrelated or stale response.
    Unmatched(Envelope<'a>),
    /// Message addressed to another client. The client dispatcher owns
    /// further delivery, including any required acknowledgement.
    Foreign(Envelope<'a>),
}

/// Storage for one connection. A saved reply borrows the receive area
/// until collection. A reliable request keeps the transmitted bytes.
pub struct Buffers<'a> {
    /// Largest outgoing transaction.
    pub request: &'a mut [u8],
    /// Receive storage, also used for short notifications. Include at
    /// least [`ACK_BYTES`] for a complete session acknowledgement.
    pub packet: &'a mut [u8],
    /// Duplicate detection records.
    pub receipts: &'a mut [Receipt],
}
/// Storage sufficient for any host delivery status.
pub const ACK_BYTES: usize = 80;
/// One active client connection. Capture this value before a receive
/// callback that accepts a session offer. Keep it with this controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Binding {
    client: u16,
    generation: u64,
}
/// One serialized CHRE client on a packet transport.
#[must_use]
pub struct Controller<'a> {
    config: Config,
    boot: ipc::Binding,
    state: State,
    tx: &'a mut [u8],
    rx: &'a mut [u8],
    receipts: &'a mut [Receipt],
    caps: Option<Capabilities>,
    pending: Option<Pending>,
    ack: Option<(Incoming, Code)>,
    saved: usize,
    generation: u64,
}
impl<'a> Controller<'a> {
    /// Attach caller-owned buffers. Keep enough duplicate records for
    /// outstanding reliable messages. An empty cache always answers
    /// reliable inbound traffic with a transient failure.
    pub fn new(
        config: Config,
        Buffers {
            request,
            packet,
            receipts,
        }: Buffers<'a>,
    ) -> Result<Self> {
        if request.is_empty() || packet.len() < ACK_BYTES {
            return Err(STORAGE);
        }
        if config.retries.attempts == 0
            || config.retries.interval.is_zero()
            || config.retries.retention.is_zero()
        {
            return Err(REQUEST);
        }
        receipts.fill(Receipt::EMPTY);
        Ok(Self {
            config,
            boot: ipc::Binding::new(),
            state: State::Attached,
            tx: request,
            rx: packet,
            receipts,
            caps: None,
            pending: None,
            ack: None,
            saved: 0,
            generation: 0,
        })
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current connection identity. A restart or orderly close retires
    /// the binding, even if the remote reuses all of its identifiers.
    pub const fn binding(&self) -> Option<Binding> {
        if matches!(
            self.state,
            State::Running | State::Waiting | State::Sending | State::Replied
        ) {
            Some(Binding {
                client: self.config.client,
                generation: self.generation,
            })
        } else {
            None
        }
    }
    /// Properties of the last correlated hub response.
    pub const fn capabilities(&self) -> Option<Capabilities> {
        self.caps
    }
    /// Pending correlation key.
    pub fn pending(&self) -> Option<Key> {
        self.pending.map(|p| p.key)
    }
    /// True while a delivery status needs publication.
    pub const fn needs_ack(&self) -> bool {
        self.ack.is_some()
    }
    /// Start after opening the transport.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Stop when no reply, outstanding request or status is pending.
    /// Close host endpoints and sessions before stopping.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.pending.is_some() || self.ack.is_some() {
            return Err(BUSY);
        }
        if self.state != State::Running {
            return Err(STATE);
        }
        self.retire();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Discard in-flight state only after externally confirmed hub reset
    /// and removal of stale channel traffic.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H) {
        self.retire();
        enter(h, &mut self.state, State::Attached);
    }
    fn revoke(&mut self) {
        self.caps = None;
        self.ack = None;
        self.saved = 0;
        self.receipts.fill(Receipt::EMPTY);
        self.tx.fill(0);
        self.rx.fill(0);
    }
    fn retire(&mut self) {
        self.revoke();
        self.boot.reset();
        self.pending = None;
        self.generation = self.generation.wrapping_add(1);
    }
    /// Invalidate capabilities, sessions and delivery receipts on hub
    /// withdrawal. Transport failures perform this automatically. The
    /// pending key remains visible until reset, without its payload.
    pub fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        self.revoke();
        enter(h, &mut self.state, State::Failed);
    }
    /// Encode a request with a response into retained storage. No
    /// transport operation occurs until [`Self::advance`].
    pub fn begin<H: Diag + ?Sized>(&mut self, h: &H, message: Message<'_>) -> Result<Key> {
        if self.pending.is_some() {
            return Err(BUSY);
        }
        if self.state != State::Running {
            return Err(STATE);
        }
        let key = outgoing(message, self.caps)?.ok_or(REQUEST)?;
        let size = Envelope {
            client: self.config.client,
            message,
        }
        .encode(self.tx)?;
        self.pending = Some(Pending::new(key, size));
        enter(h, &mut self.state, State::Sending);
        Ok(key)
    }
    /// Withdraw a transaction before its first publication.
    pub fn cancel_unsent<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Sending {
            return Err(STATE);
        }
        self.pending = None;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Give up an expired reliable send. Any late status becomes an
    /// unmatched message. The caller must avoid reusing its sequence.
    pub fn abandon_delivery<H: Clock + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let current = self.pending.ok_or(STATE)?;
        if self.state != State::Waiting || !current.key.reliable() {
            return Err(STATE);
        }
        if !current.expired(h.now(), self.config) {
            return Err(BUSY);
        }
        self.pending = None;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        self.lost(h);
        e
    }
    fn verify(&mut self, p: &(impl Packet + ?Sized), h: &(impl Diag + ?Sized)) -> Result<()> {
        if !self.boot.bind(p.generation()) {
            return Err(self.fail(h, Error::Gone));
        }
        Ok(())
    }
    fn publish<P: Packet + ?Sized, H: Clock + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<bool> {
        let current = self.pending.ok_or(STATE)?;
        if !p
            .try_send(&self.tx[..current.size])
            .map_err(|e| self.fail(h, transport(e)))?
        {
            return Ok(false);
        }
        let now = h.now();
        let pending = self.pending.as_mut().ok_or(STATE)?;
        pending.attempts = pending.attempts.saturating_add(1);
        pending.last = now;
        if pending.started.is_none() {
            pending.started = Some(now);
            enter(h, &mut self.state, State::Waiting);
        }
        Ok(true)
    }
    fn short<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        message: Message<'_>,
    ) -> Result<bool> {
        let n = Envelope {
            client: self.config.client,
            message,
        }
        .encode(self.rx)?;
        p.try_send(&self.rx[..n])
            .map_err(|e| self.fail(h, transport(e)))
    }
    /// Try to publish one automatic delivery status. Returns true when
    /// there is no longer any status pending.
    pub fn try_ack<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<bool> {
        if !matches!(self.state, State::Running | State::Sending | State::Waiting) {
            return Err(STATE);
        }
        self.verify(p, h)?;
        let Some((incoming, code)) = self.ack else {
            return Ok(true);
        };
        if !self.short(p, h, incoming.reply(code))? {
            return Ok(false);
        }
        self.ack = None;
        Ok(true)
    }
    /// Publish a message without an expected response, including an
    /// ordinary nanoapp message. Pending automatic statuses take priority.
    /// On false, retry the same notification.
    pub fn try_notify<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        message: Message<'_>,
    ) -> Result<bool> {
        if !matches!(self.state, State::Running | State::Waiting) {
            return Err(STATE);
        }
        self.verify(p, h)?;
        if outgoing(message, self.caps)?.is_some() {
            return Err(REQUEST);
        }
        if self.ack.is_some() {
            self.try_ack(p, h)?;
            return Ok(false);
        }
        self.short(p, h, message)
    }
    /// Bounded publication of a one-way message.
    pub async fn notify<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        message: Message<'_>,
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Publish, self.config.timeouts.publish);
        loop {
            if self.try_notify(p, h, message)? {
                return wait.ready(Ok(()));
            }
            wait.not_yet_unread().await?;
        }
    }
    fn dispatch<H: Clock + Diag + ?Sized>(
        &mut self,
        h: &H,
        n: usize,
        notices: &mut impl FnMut(Notice<'_>) -> Code,
    ) -> Result<Step> {
        let envelope = Envelope::parse(&self.rx[..n])?;
        let message = envelope.message;
        let client = self.config.client;
        if envelope.client != client && envelope.client != UNSPECIFIED_CLIENT {
            notices(Notice::Foreign(envelope));
            return Ok(Step::Received);
        }
        if let Some(pending) = self
            .pending
            .as_mut()
            .filter(|_| self.state == State::Waiting)
        {
            if pending.key == Key::Dump
                && envelope.client == client
                && let Message::DumpData(data) = message
            {
                pending.count = pending
                    .count
                    .checked_add(1)
                    .ok_or(Error::Device(Fault::DumpCount))?;
                notices(Notice::Dump(data));
                return Ok(Step::Received);
            }
            if pending.key.matches(client, envelope) {
                let transient = match message {
                    Message::Delivery(d) => d.code == Code::TRANSIENT,
                    Message::SessionDelivery(d) => d.delivery.code == Code::TRANSIENT,
                    _ => false,
                };
                if transient
                    && pending.attempts < self.config.retries.attempts
                    && !pending.expired(h.now(), self.config)
                {
                    return Ok(Step::Received);
                }
                if let Message::Hub(info) = message {
                    self.caps = Some(info.into());
                }
                self.saved = n;
                enter(h, &mut self.state, State::Replied);
                return Ok(Step::Ready);
            }
        }
        let denied = matches!(message,Message::Nanoapp(m) if !m.declared());
        if let Some(incoming) = Incoming::read(envelope) {
            let now = h.now();
            let code = if denied {
                Code::PERMISSION_DENIED
            } else {
                match lookup(self.receipts, incoming, now, self.config.retries.retention) {
                    Lookup::Seen(code) => code,
                    Lookup::Full => Code::TRANSIENT,
                    Lookup::New(receipt) => {
                        let code = notices(Notice::Incoming(envelope));
                        receipt.save(incoming, now, code);
                        code
                    }
                }
            };
            self.ack = Some((incoming, code));
        } else if denied {
            return Err(Error::Device(Fault::Permission));
        } else if matches!(
            message,
            Message::Hub(_)
                | Message::Apps(_)
                | Message::Loaded(_)
                | Message::Unloaded(_)
                | Message::DumpResult(_)
                | Message::DumpData(_)
                | Message::Tested(_)
                | Message::PulseResponse
                | Message::Delivery(_)
                | Message::SocketResult(_)
                | Message::Directory(_)
                | Message::SessionDelivery(_)
        ) {
            notices(Notice::Unmatched(envelope));
        } else {
            notices(Notice::Incoming(envelope));
        }
        Ok(Step::Received)
    }
    /// Bounded service step. Publish any required delivery status before
    /// consuming another incoming packet. Retry reliable traffic only
    /// within its time window, using the retained encoded frame.
    pub fn advance<P: Packet + ?Sized, H: Clock + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notices: &mut impl FnMut(Notice<'_>) -> Code,
    ) -> Result<Step> {
        match self.state {
            State::Replied => {
                self.verify(p, h)?;
                return Ok(Step::Ready);
            }
            State::Waiting | State::Sending | State::Running => self.verify(p, h)?,
            _ => return Err(STATE),
        }
        if self.ack.is_some() {
            return Ok(if self.try_ack(p, h)? {
                Step::Acknowledged
            } else {
                Step::Blocked
            });
        }
        if self.state == State::Sending && self.publish(p, h)? {
            return Ok(Step::Sent);
        }
        let packet = p
            .try_recv(self.rx)
            .map_err(|e| self.fail(h, transport(e)))?;
        let step = if let Some(n) = packet {
            if n > self.rx.len() {
                return Err(self.fail(h, Error::Device(Fault::Length(n))));
            }
            self.dispatch(h, n, notices)?
        } else if self.state == State::Sending {
            Step::Blocked
        } else {
            Step::Idle
        };
        if self.state == State::Waiting
            && self.ack.is_none()
            && self.pending.is_some_and(|t| t.retry(h.now(), self.config))
        {
            return Ok(if self.publish(p, h)? {
                Step::Sent
            } else {
                Step::Blocked
            });
        }
        Ok(step)
    }
    /// Consume the retained reply. Load, unload and self-test success
    /// fields belong to the application protocol and remain visible.
    pub fn complete<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Message<'_>> {
        if self.state != State::Replied {
            return Err(STATE);
        }
        let pending = self.pending.take().ok_or(STATE)?;
        enter(h, &mut self.state, State::Running);
        let reply = Envelope::parse(&self.rx[..self.saved])?.message;
        if let Message::DumpResult(result) = reply
            && result.count != pending.count
        {
            return Err(Error::Device(Fault::DumpCount));
        }
        Ok(reply)
    }
    /// Await a previously started transaction. Cancellation and timeouts
    /// retain the key and encoded bytes. Late responses remain collectable.
    pub async fn finish<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notices: &mut impl FnMut(Notice<'_>) -> Code,
    ) -> Result<Message<'_>> {
        let (label, bound) = self.pending.ok_or(STATE)?.key.wait(self.config.timeouts);
        let mut wait = Paced::start(h, label, bound);
        loop {
            if self.advance(p, h, notices)? == Step::Ready {
                return wait.ready(self.complete(h));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Begin a new request and await a correlated response.
    pub async fn execute<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        message: Message<'_>,
        notices: &mut impl FnMut(Notice<'_>) -> Code,
    ) -> Result<Message<'_>> {
        self.begin(h, message)?;
        self.finish(p, h, notices).await
    }
    /// Transfer all remaining nanoapp fragments. A cancelled call resumes
    /// only on the original binding when the retained transaction and
    /// complete fragment bytes agree. Use a fresh loader after reset.
    pub async fn load<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        loader: &mut Loader<'_>,
        notices: &mut impl FnMut(Notice<'_>) -> Code,
    ) -> Result<()> {
        let binding = self.binding().ok_or(STATE)?;
        if loader.binding.is_some_and(|old| old != binding) {
            return Err(FRAGMENT);
        }
        if loader.failed() {
            return Err(STATE);
        }
        while let Some(request) = loader.request() {
            if let Some(pending) = self.pending {
                let Message::Load(sent) = Envelope::parse(&self.tx[..pending.size])?.message else {
                    return Err(BUSY);
                };
                if sent != request {
                    return Err(FRAGMENT);
                }
            } else {
                self.begin(h, Message::Load(request))?;
            }
            loader.binding = Some(binding);
            let Message::Loaded(reply) = self.finish(p, h, notices).await? else {
                return Err(STATE);
            };
            loader.accept(reply)?;
        }
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn stale_offer_rejects_reused_number() {
    use crate::{
        session::{Session, State as SessionState},
        wire::{EndpointId, OpenSession, Reason, SessionClosed},
    };
    let prior = Binding {
        client: kani::any(),
        generation: kani::any(),
    };
    let renewed = Binding {
        generation: prior.generation.wrapping_add(1),
        ..prior
    };
    let id = kani::any::<u16>();
    let mut offer = Session::offered(
        prior,
        OpenSession {
            id,
            from: EndpointId {
                hub: 1,
                endpoint: 2,
            },
            to: EndpointId {
                hub: 3,
                endpoint: 4,
            },
            descriptor: &[],
        },
    );
    let event = Message::SessionClosed(SessionClosed {
        id,
        reason: Reason::CLOSED,
    });
    assert!(!offer.observe(renewed, event));
    assert_eq!(offer.state(), SessionState::Offered);
    assert!(offer.observe(prior, event));
    assert_eq!(offer.state(), SessionState::Closed(Reason::CLOSED));
}
