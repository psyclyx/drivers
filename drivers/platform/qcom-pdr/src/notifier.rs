//! Service listener with an independent indication acknowledgement path.
//!
//! linux: drivers/soc/qcom/service-notifier.c send_ind_ack,
//! service_notif_register_notifier and service_notif_pd_restart.
//! Keep receiving commands while an ACK is in flight. A restart can
//! trigger early-down notices before the restart reply.
use crate::{
    Domain, Error, Fault, Result, ServiceState, State, Wait,
    error::{LISTENER, NAME, STATE, STORAGE, channel, frame, transport},
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, wait::Paced};
use ipc::{
    Packet,
    qmi::{Channel, Step},
};
use qmi::{
    Header, Kind, Message, Status,
    servreg::notify::{self, Action, Response, Update},
};
/// Reason for losing the service endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Root {
    /// Service disappeared.
    Lost,
    /// Remote fatal error.
    Fatal,
    /// Watchdog timeout.
    Watchdog,
    /// Planned shutdown.
    Shutdown,
}

/// Source of a local state transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cause {
    /// Listener registration result.
    Registration,
    /// Service state response.
    Query,
    /// Service update carrying an acknowledgement ID.
    Indication(u16),
    /// Root processor went away.
    Root(Root),
}

/// Notification delivered to a local client before remote acknowledgement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Change {
    /// Previously observed state.
    pub previous: ServiceState,
    /// New observed state.
    pub current: ServiceState,
    /// Origin of the change.
    pub cause: Cause,
}

/// Authorized command on one remote service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    /// Register or remove a listener.
    Register(bool),
    /// Query the current state.
    Query,
    /// Request a protection-domain restart.
    Restart,
}

impl Request {
    const fn action(self) -> Action {
        match self {
            Self::Register(on) => Action::Register(on),
            Self::Query => Action::Query,
            Self::Restart => Action::Restart,
        }
    }
}
/// Confirmed command result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Outcome {
    /// Original command.
    pub request: Request,
    /// State carried by this reply, if present.
    pub reported: Option<ServiceState>,
    /// Latest observed state, including intervening updates.
    pub current: ServiceState,
}

/// One service dispatch step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Waiting for packets.
    Idle,
    /// Sent a command or received unrelated traffic.
    Progress,
    /// Update accepted into the acknowledgement queue.
    Update(u16),
    /// Acknowledgement published.
    Sent(u16),
    /// Acknowledgement accepted by the notifier. Never comes with
    /// [`Notifier::without_ack_replies`].
    Confirmed(u16),
    /// Primary command reply received.
    Replied,
}

/// Storage for one unacknowledged update.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Receipt {
    transaction: u16,
    state: ServiceState,
}
impl Receipt {
    /// Empty entry before queue attachment.
    pub const EMPTY: Self = Self {
        transaction: 0,
        state: ServiceState::Uninitialized,
    };
}
#[derive(Clone, Copy)]
struct Flight {
    header: Header,
    sent: bool,
}
struct Queue<'a> {
    entries: &'a mut [Receipt],
    head: usize,
    len: usize,
    flight: Option<Flight>,
}
pub(crate) fn ring(head: usize, offset: usize, len: usize) -> Option<usize> {
    if head >= len || offset >= len {
        return None;
    }
    let left = len - head;
    Some(if offset < left {
        head + offset
    } else {
        offset - left
    })
}
impl Queue<'_> {
    fn slot(&self, offset: usize) -> Result<usize> {
        ring(self.head, offset, self.entries.len()).ok_or(Error::Device(Fault::Overflow))
    }
    fn first(&self) -> Result<Receipt> {
        if self.len == 0 {
            return Err(LISTENER);
        }
        Ok(self.entries[self.head])
    }
    fn push(&mut self, item: Receipt) -> Result<bool> {
        for i in 0..self.len {
            let previous = self.entries[self.slot(i)?];
            if previous.transaction == item.transaction {
                if previous.state != item.state {
                    return Err(LISTENER);
                }
                return Ok(false);
            }
        }
        let at = self.slot(self.len)?;
        self.entries[at] = item;
        self.len += 1;
        Ok(true)
    }
    fn pop(&mut self) -> Result<u16> {
        let returned = self.first()?;
        self.head = if self.head + 1 == self.entries.len() {
            0
        } else {
            self.head + 1
        };
        self.len -= 1;
        self.flight = None;
        Ok(returned.transaction)
    }
    fn clear(&mut self) {
        self.len = 0;
        self.head = 0;
        self.flight = None;
    }
}
#[derive(Clone, Copy)]
struct Pending {
    request: Request,
    updated: bool,
}
#[derive(Clone, Copy)]
enum Notice {
    Other,
    Update(Receipt),
    Ack(Status),
}
fn notice(m: Message<'_>, domain: &Domain, flight: Option<Flight>) -> Result<Notice> {
    if let Some(f) = flight.filter(|f| f.sent)
        && m.header.matches(f.header)
    {
        return Ok(Notice::Ack(Response::parse(m).map_err(frame)?.status));
    }
    if m.header.kind == Kind::Indication && m.header.id == notify::UPDATED {
        let update = Update::parse(m).map_err(frame)?;
        if update.name == domain.name.bytes() {
            return Ok(Notice::Update(Receipt {
                transaction: update.transaction,
                state: update.current,
            }));
        }
    }
    Ok(Notice::Other)
}
/// One connected service listener. Use one endpoint per domain so
/// matching the full service path and peer identity is unambiguous.
#[must_use]
pub struct Notifier<'a> {
    link: Channel<[u8; notify::MAX_REQUEST], [u8; notify::MAX_RECEIVE]>,
    domain: Domain,
    state: State,
    current: ServiceState,
    registered: bool,
    queue: Queue<'a>,
    pending: Option<Pending>,
    result: Option<Result<Outcome>>,
    timeout: Bound,
    confirm: bool,
}
impl<'a> Notifier<'a> {
    /// Bind a previously resolved domain and caller-owned receipt queue.
    pub fn new(domain: Domain, receipts: &'a mut [Receipt], timeout: Bound) -> Result<Self> {
        if domain.name.bytes().is_empty() {
            return Err(NAME);
        }
        if receipts.is_empty() {
            return Err(STORAGE);
        }
        let link =
            Channel::new([0; notify::MAX_REQUEST], [0; notify::MAX_RECEIVE]).map_err(channel)?;
        Ok(Self {
            link,
            domain,
            state: State::Attached,
            current: ServiceState::Uninitialized,
            registered: false,
            queue: Queue {
                entries: receipts,
                head: 0,
                len: 0,
                flight: None,
            },
            pending: None,
            result: None,
            timeout,
            confirm: true,
        })
    }
    /// Take an update for acknowledged once the acknowledgement is sent, as
    /// Linux 6.12 does for the firmware of SM8850. The reply to it is dropped
    /// when it comes, a rejection too. SM4350 waits for each.
    /// linux: pdr_send_indack_msg
    pub fn without_ack_replies(mut self) -> Self {
        self.confirm = false;
        self
    }
    /// Connected target.
    pub const fn domain(&self) -> Domain {
        self.domain
    }
    /// Endpoint lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last observed domain state.
    pub const fn current(&self) -> ServiceState {
        self.current
    }
    /// Confirmed listener registration.
    pub const fn registered(&self) -> bool {
        self.registered
    }
    /// Number of updates still awaiting remote acknowledgement.
    pub const fn outstanding(&self) -> usize {
        self.queue.len
    }
    /// True while a command or its retained reply belongs to the caller.
    pub const fn pending(&self) -> bool {
        self.pending.is_some() || self.result.is_some()
    }
    /// Mark this listener bound to its domain endpoint.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.current = ServiceState::Uninitialized;
        enter(h, &mut self.state, State::Online);
        Ok(())
    }
    /// Stage one command. Retire any preceding result and drain its ACKs first.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), request: Request) -> Result<()> {
        if self.state != State::Online || self.pending() || self.outstanding() != 0 {
            return Err(STATE);
        }
        let packet = notify::Request {
            name: self.domain.name.bytes(),
            action: request.action(),
        };
        self.link
            .begin(h, |dst, id| packet.write(dst, id))
            .map_err(channel)?;
        self.pending = Some(Pending {
            request,
            updated: false,
        });
        Ok(())
    }
    /// Cancel a command before publication. Pending indications are retained.
    pub fn cancel(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.link.cancel_unsent(h).map_err(channel)?;
        self.pending = None;
        Ok(())
    }
    fn change(&mut self, value: ServiceState, cause: Cause, handle: &mut impl FnMut(Change)) {
        if self.current != value {
            let previous = core::mem::replace(&mut self.current, value);
            if let Some(Ok(reply)) = self.result.as_mut() {
                reply.current = value;
            }
            handle(Change {
                previous,
                current: value,
                cause,
            });
        }
    }
    fn response(
        &mut self,
        h: &(impl Diag + ?Sized),
        handle: &mut impl FnMut(Change),
    ) -> Result<Event> {
        let reply = Response::parse(self.link.complete(h).map_err(channel)?).map_err(frame)?;
        let pending = self.pending.take().ok_or(LISTENER)?;
        if !reply.status.is_ok() {
            self.result = Some(Err(Error::Device(Fault::Status(reply.status))));
            return Ok(Event::Replied);
        }
        if let Request::Register(on) = pending.request {
            self.registered = on;
        }
        if let Some(state) = reply.current
            && !pending.updated
        {
            let cause = if pending.request == Request::Query {
                Cause::Query
            } else {
                Cause::Registration
            };
            self.change(state, cause, handle);
        }
        self.result = Some(Ok(Outcome {
            request: pending.request,
            reported: reply.current,
            current: self.current,
        }));
        Ok(Event::Replied)
    }
    fn received(&mut self, notice: Notice, handle: &mut impl FnMut(Change)) -> Result<Event> {
        match notice {
            Notice::Other => Ok(Event::Progress),
            Notice::Ack(status) => {
                if !status.is_ok() {
                    return Err(Error::Device(Fault::Status(status)));
                }
                self.queue.pop().map(Event::Confirmed)
            }
            Notice::Update(receipt) => {
                if self.queue.push(receipt)? {
                    if let Some(pending) = self.pending.as_mut() {
                        pending.updated = true;
                    }
                    self.change(
                        receipt.state,
                        Cause::Indication(receipt.transaction),
                        handle,
                    );
                }
                Ok(Event::Update(receipt.transaction))
            }
        }
    }
    fn try_ack(&mut self, p: &mut (impl Packet + ?Sized)) -> Result<Option<Event>> {
        if self.queue.len == 0 {
            return Ok(None);
        }
        let first = self.queue.first()?;
        let flight = self.queue.flight.get_or_insert_with(|| Flight {
            header: self.link.auxiliary(notify::ACK),
            sent: false,
        });
        if flight.sent {
            return Ok(None);
        }
        let packet = notify::Request {
            name: self.domain.name.bytes(),
            action: Action::Acknowledge(first.transaction),
        };
        let mut bytes = [0; notify::MAX_REQUEST];
        let n = packet
            .write(&mut bytes, flight.header.transaction)
            .map_err(frame)?;
        if !p.try_send(&bytes[..n]).map_err(transport)? {
            return Ok(None);
        }
        flight.sent = true;
        if !self.confirm {
            self.queue.pop()?;
        }
        Ok(Some(Event::Sent(first.transaction)))
    }
    fn advance(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
        handle: &mut impl FnMut(Change),
    ) -> Result<Event> {
        self.link
            .verify_transport(p.generation(), h)
            .map_err(channel)?;
        if let Some(event) = self.try_ack(p)? {
            return Ok(event);
        }
        let mut received = Ok(Notice::Other);
        let step = self
            .link
            .step(p, h, &mut |msg| {
                received = notice(msg, &self.domain, self.queue.flight);
            })
            .map_err(channel)?;
        match step {
            Step::Idle | Step::Blocked => Ok(Event::Idle),
            Step::Sent => Ok(Event::Progress),
            Step::Notice => self.received(received?, handle),
            Step::Reply => self.response(h, handle),
        }
    }
    /// Process one incoming message or publish a pending packet. State changes
    /// are delivered synchronously, before acknowledging firmware. Duplicate
    /// states still require acknowledgements but do not trigger the callback.
    pub fn step(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
        handle: &mut impl FnMut(Change),
    ) -> Result<Event> {
        if self.state != State::Online {
            return Err(STATE);
        }
        let result = self.advance(p, h, handle);
        if result.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    /// Take the result of a primary command once all matching updates have
    /// been acknowledged. Service rejections are reported here.
    pub fn take(&mut self) -> Result<Outcome> {
        if self.state != State::Online || self.outstanding() != 0 {
            return Err(STATE);
        }
        self.result.take().ok_or(STATE)?
    }
    async fn drive(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        handle: &mut impl FnMut(Change),
        command: bool,
    ) -> Result<()> {
        if self.state != State::Online {
            return Err(STATE);
        }
        let mut wait = Paced::start(h, Wait::Listener, self.timeout);
        while self.outstanding() != 0 || command && self.pending.is_some() {
            self.step(p, h, handle)?;
            if self.outstanding() != 0 || command && self.pending.is_some() {
                wait.not_yet_unread().await?;
            }
        }
        wait.ready(Ok(()))
    }
    /// Flush all queued acknowledgement transactions. Interleaved
    /// solicited responses remain available through [`Self::take`].
    pub async fn drain(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        handle: &mut impl FnMut(Change),
    ) -> Result<()> {
        self.drive(p, h, handle, false).await
    }
    /// Resume an in-flight command and finish its acknowledgements.
    pub async fn finish(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        handle: &mut impl FnMut(Change),
    ) -> Result<Outcome> {
        if !self.pending() {
            return Err(STATE);
        }
        self.drive(p, h, handle, true).await?;
        self.take()
    }
    /// Execute a listener request or authorized restart.
    pub async fn execute(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        request: Request,
        handle: &mut impl FnMut(Change),
    ) -> Result<Outcome> {
        self.begin(h, request)?;
        self.finish(p, h, handle).await
    }
    /// Stop after the listener has been removed and receipts drained.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Online
            || self.pending()
            || self.registered
            || self.outstanding() != 0
        {
            return Err(STATE);
        }
        self.link.reset(h);
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Forced disconnect. Invalidate transactions and notify clients
    /// of a down transition before rebinding.
    pub fn disconnect(
        &mut self,
        h: &(impl Diag + ?Sized),
        cause: Root,
        handle: &mut impl FnMut(Change),
    ) {
        self.link.reset(h);
        self.pending = None;
        self.result = None;
        self.registered = false;
        self.queue.clear();
        self.change(ServiceState::Down, Cause::Root(cause), handle);
        enter(h, &mut self.state, State::Stopped);
    }
}
