//! Wireless messaging service. A queued acknowledgement retains the
//! transaction and transport only. The caller consumes each PDU in its
//! callback, chooses its disposition and supplies any negative cause.
mod commands;
use crate::{
    Controller, Endpoint, Key, Outcome, Result, Timeouts,
    bits::Bits,
    controller::private::Service,
    error::{CHANGED, CONFIG, CONFLICT, STATE, frame},
    pending::Tracker,
};
use hw::{Bound, Diag};
use ipc::Packet;
use qmi::{
    Header, Kind, Message, ServiceError, ServiceResult, Status,
    radio::{Failure, Method, Notice, Reply},
    wms::{self, extended as sms},
};

/// Information needed to acknowledge an incoming PDU. Keep the ticket
/// with its issuing controller. Its private generation changes whenever
/// the service or subscription is reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket {
    generation: u64,
    /// Service-side delivery identifier.
    pub transaction: u32,
    /// CDMA or 3GPP protocol.
    pub protocol: u8,
    /// IMS transport indication.
    pub ims: Option<bool>,
}
impl Ticket {
    /// Construct an unbound wire acknowledgement, preserving the delivery
    /// transport. For tickets retained across event dispatch, prefer
    /// [Messages::reply] to check the current service binding.
    pub const fn reply(self, success: bool) -> wms::Ack {
        wms::Ack {
            receipt: wms::Receipt {
                transaction: self.transaction,
                protocol: self.protocol,
                success,
            },
            cdma: None,
            gsm: None,
            ims: self.ims,
        }
    }
    fn from_delivery(generation: u64, v: wms::Delivery<'_>) -> ServiceResult<Option<Self>> {
        let Some(t) = v.transfer else {
            return Ok(None);
        };
        match t.ack {
            wms::NO_ACK => return Ok(None),
            wms::ACK => (),
            _ => return Err(ServiceError::Value(17)),
        }
        let protocol = v.mode.unwrap_or(u8::from(t.pdu.format != wms::CDMA));
        if protocol > 1 {
            return Err(ServiceError::Value(18));
        }
        Ok(Some(Self {
            generation,
            transaction: t.transaction,
            protocol,
            ims: v.ims,
        }))
    }
}
/// Outcome of one incoming delivery.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Delivery {
    /// A stored message, service report, broadcast or direct transfer without a receipt.
    NoAck,
    /// The receipt was recorded and awaits the host's decision.
    Queued(Ticket),
    /// This delivery is already pending.
    Repeated(Ticket),
    /// Host storage is full. Save this ticket and use [`Controller::admit`]
    /// once an earlier receipt has completed.
    Full(Ticket),
}
/// One completed acknowledgement operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Acknowledged {
    /// Original delivery.
    pub ticket: Ticket,
    /// Service-level status.
    pub status: Status,
    /// Network receipt failure. Zero is a failure code when present.
    pub failure: Option<u8>,
}
impl Acknowledged {
    /// The service reported no delivery-receipt failure.
    pub const fn accepted(self) -> bool {
        self.status.is_ok() && self.failure.is_none()
    }
}
/// A direct or deferred message submission result.
#[derive(Clone, Copy, Debug)]
pub struct Submission {
    /// Service status.
    pub status: Status,
    /// Assigned reference when supplied.
    pub id: Option<u16>,
    /// Additional network delivery failure information.
    pub details: wms::Failure,
}
impl Submission {
    fn from_stored(status: Status, v: wms::Result) -> Self {
        Self {
            status,
            id: v.id,
            details: wms::Failure {
                cdma: v.cdma,
                class: v.class,
                gsm: v.gsm,
                failure: v.failure,
            },
        }
    }
}
/// Notifications and auxiliary completions.
#[derive(Clone, Copy)]
pub enum Event<'a> {
    /// Incoming PDU or storage notification and any acknowledgement obligation.
    Incoming(&'a wms::Delivery<'a>, Delivery),
    /// SMS center address changed.
    Center(wms::Center<'a>),
    /// Network registration status.
    Registration(u8),
    /// Message storage exhausted.
    Full(sms::Store),
    /// Waiting message categories.
    Waiting(sms::Waiting<'a>),
    /// New SMS transport layer.
    Layer(sms::TransportEvent),
    /// SMS call status.
    Call(u8),
    /// Matched transmission result.
    Sent(Key, sms::Outcome<'a>),
    /// Result of a side or deferred acknowledgement.
    Acknowledged(Acknowledged),
    /// Stale deferred response.
    Stale(Key),
    /// SMS service readiness.
    Ready(u32),
    /// Cell broadcast selection changed.
    Broadcast(sms::Broadcast<'a>),
    /// Uncorrelated response or other service traffic.
    Other(Header),
}
/// Messaging client. The const parameter bounds in-driver receipt storage.
pub struct Messages<const N: usize = 8> {
    generation: u64,
    tickets: [Option<Ticket>; N],
    ack: Option<Ticket>,
    side: Option<Ticket>,
    last_ack: Option<Acknowledged>,
    last: Option<Submission>,
    tracker: Tracker,
    next: Option<Key>,
    subscription: Option<u8>,
    index: u8,
    primary: Option<bool>,
    selected: wms::Registration,
    reports: wms::Reports,
    next_selection: wms::Registration,
    next_reports: wms::Reports,
    network: Option<u8>,
    layer: sms::Layer,
    ready: Option<u32>,
    changed: Bits,
    choice: bool,
}
impl<const N: usize> Default for Messages<N> {
    fn default() -> Self {
        Self {
            generation: 0,
            tickets: [None; N],
            ack: None,
            side: None,
            last_ack: None,
            last: None,
            tracker: Tracker::default(),
            next: None,
            subscription: None,
            index: 0,
            primary: None,
            selected: wms::Registration::default(),
            reports: wms::Reports::default(),
            next_selection: wms::Registration::default(),
            next_reports: wms::Reports::default(),
            network: None,
            layer: sms::Layer::default(),
            ready: None,
            changed: Bits::default(),
            choice: false,
        }
    }
}
impl<const N: usize> Messages<N> {
    /// Deliveries that have not received a successful acknowledgement.
    pub fn tickets(&self) -> impl Iterator<Item = Ticket> + '_ {
        self.tickets.iter().copied().flatten()
    }
    /// Validate a pending receipt against this service and subscription
    /// before producing its wire form. A bare QMI acknowledgement carries
    /// no connection identity. Send it only on this live binding.
    pub fn reply(&self, ticket: Ticket, success: bool) -> Result<wms::Ack> {
        self.current(ticket)?;
        let ack = ticket.reply(success);
        self.check(ack)?;
        Ok(ack)
    }
    fn current(&self, ticket: Ticket) -> Result<()> {
        if ticket.generation != self.generation {
            return Err(CHANGED);
        }
        Ok(())
    }
    /// Last completed receipt, including negative status.
    pub const fn acknowledged(&self) -> Option<Acknowledged> {
        self.last_ack
    }
    /// Last direct or deferred submission result.
    pub const fn submission(&self) -> Option<Submission> {
        self.last
    }
    /// Pending deferred service result.
    pub const fn pending(&self) -> Option<Key> {
        self.tracker.pending
    }
    /// Last matched deferred status.
    pub const fn outcome(&self) -> Option<Outcome> {
        self.tracker.outcome
    }
    /// Active service subscription.
    pub const fn binding(&self) -> Option<u8> {
        self.subscription
    }
    /// Primary messaging client status.
    pub const fn primary(&self) -> Option<bool> {
        self.primary
    }
    /// Registered network and storage events.
    pub const fn subscriptions(&self) -> wms::Registration {
        self.selected
    }
    /// Incoming traffic notification preferences.
    pub const fn reports(&self) -> wms::Reports {
        self.reports
    }
    /// Network registration status.
    pub const fn registration(&self) -> Option<u8> {
        self.network
    }
    /// Current transport layer availability and capability.
    pub const fn layer(&self) -> sms::Layer {
        self.layer
    }
    /// Service readiness mask, bit zero for 3GPP and bit one for 3GPP2.
    pub const fn ready(&self) -> Option<u32> {
        self.ready
    }
    fn enqueue(&mut self, t: Ticket) -> Delivery {
        if self.tickets.contains(&Some(t)) {
            return Delivery::Repeated(t);
        }
        if let Some(slot) = self.tickets.iter_mut().find(|s| s.is_none()) {
            *slot = Some(t);
            Delivery::Queued(t)
        } else {
            Delivery::Full(t)
        }
    }
    fn check(&self, v: wms::Ack) -> Result<Ticket> {
        let r = v.receipt;
        if r.protocol > 1
            || v.cdma.is_some() && (r.protocol != 0 || r.success)
            || v.gsm.is_some() && (r.protocol != 1 || r.success)
        {
            return Err(CONFIG);
        }
        let key = Ticket {
            generation: self.generation,
            transaction: r.transaction,
            protocol: r.protocol,
            ims: v.ims,
        };
        if !self.tickets.contains(&Some(key)) || self.ack == Some(key) || self.side == Some(key) {
            return Err(STATE);
        }
        Ok(key)
    }
    fn acknowledge(&mut self, ticket: Ticket, status: Status, failure: Option<u8>) -> Acknowledged {
        let result = Acknowledged {
            ticket,
            status,
            failure,
        };
        if result.accepted()
            && let Some(entry) = self.tickets.iter_mut().find(|v| **v == Some(ticket))
        {
            *entry = None;
        }
        self.last_ack = Some(result);
        result
    }
    fn completed(&mut self, id: u16, v: sms::Outcome<'_>, notify: &mut impl FnMut(Event<'_>)) {
        let key = Key::new(id, v.token);
        if self.tracker.complete(key, v.result) {
            let status = if v.result == 0 {
                Status::OK
            } else {
                Status::failure(v.result)
            };
            self.last = Some(Submission {
                status,
                id: v.id,
                details: wms::Failure {
                    cdma: v.cdma,
                    class: v.class,
                    gsm: v.gsm,
                    failure: v.failure,
                },
            });
            notify(Event::Sent(key, v));
        } else {
            notify(Event::Stale(key));
        }
    }
}
impl<const N: usize> Endpoint for Messages<N> {
    const SERVICE: u32 = wms::SERVICE;
    type Event<'a> = Event<'a>;
}
impl<const N: usize> Service for Messages<N> {
    fn reset(&mut self) {
        *self = Self {
            generation: self.generation.wrapping_add(1),
            ..Self::default()
        };
    }
    fn active(&self) -> bool {
        self.tickets.iter().any(Option::is_some)
    }
    fn draining(&self, t: Timeouts) -> Option<Bound> {
        self.pending().map(|_| t.control)
    }
    fn allows(&self, id: u16) -> bool {
        if self.pending().is_some() && id != wms::Acknowledge::ID {
            return false;
        }
        !(self.active() && matches!(id, wms::Reset::ID | sms::Bind::ID))
    }
    fn cancelled(&mut self, id: u16) {
        self.next = None;
        if matches!(id, wms::Acknowledge::ID | sms::Acknowledge::ID) {
            self.ack = None;
        }
    }
    fn sent(&mut self, key: Header) {
        self.changed = Bits::default();
        if let Some(next) = self.next.take().filter(|n| n.id == key.id) {
            self.tracker.start(next);
        }
        if matches!(
            key.id,
            wms::Submit::ID | wms::SendStored::ID | sms::Submit::ID | sms::SendStored::ID
        ) {
            self.last = None;
        }
    }
    fn rejected(&mut self, id: u16, f: Failure<'_>) -> Result<()> {
        if matches!(
            id,
            sms::Submit::ID | sms::SendStored::ID | sms::Acknowledge::ID
        ) {
            self.tracker.reject()?;
        }
        match id {
            wms::Acknowledge::ID | sms::Acknowledge::ID => {
                let t = self.ack.take().ok_or(CONFLICT)?;
                let data = if id == wms::Acknowledge::ID {
                    f.detail::<wms::Acknowledged>().map_err(frame)?.failure
                } else {
                    None
                };
                self.acknowledge(t, f.status, data);
            }
            wms::Submit::ID => {
                self.last = Some(Submission {
                    status: f.status,
                    id: None,
                    details: f.detail().map_err(frame)?,
                });
            }
            wms::SendStored::ID => {
                self.last = Some(Submission::from_stored(
                    f.status,
                    f.detail().map_err(frame)?,
                ));
            }
            _ => (),
        }
        Ok(())
    }
    fn observe(
        &mut self,
        msg: Message<'_>,
        side: Option<Header>,
        notify: &mut impl FnMut(Event<'_>),
    ) -> ServiceResult<()> {
        if side.is_some_and(|key| msg.header.matches(key)) {
            let ticket = self
                .side
                .take()
                .ok_or(ServiceError::Unexpected(msg.header))?;
            let (status, failure) = match wms::Acknowledge.reply(msg)? {
                Reply::Success(v) => (Status::OK, v.failure),
                Reply::Rejected(f) => (f.status, f.detail::<wms::Acknowledged>()?.failure),
            };
            notify(Event::Acknowledged(
                self.acknowledge(ticket, status, failure),
            ));
            return Ok(());
        }
        if msg.header.kind != Kind::Indication {
            notify(Event::Other(msg.header));
            return Ok(());
        }
        let id = msg.header.id;
        match id {
            wms::Incoming::ID => {
                let data = wms::Incoming.read(msg)?;
                let result = Ticket::from_delivery(self.generation, data)?
                    .map_or(Delivery::NoAck, |t| self.enqueue(t));
                notify(Event::Incoming(&data, result));
            }
            wms::CenterChanged::ID => notify(Event::Center(wms::CenterChanged.read(msg)?)),
            wms::RegistrationChanged::ID => {
                let status = wms::RegistrationChanged.read(msg)?.status;
                self.network = Some(status);
                self.changed.insert(wms::GetRegistration::ID as u8);
                notify(Event::Registration(status));
            }
            sms::MemoryFull::ID => notify(Event::Full(sms::MemoryFull.read(msg)?.store)),
            sms::WaitingChanged::ID => notify(Event::Waiting(sms::WaitingChanged.read(msg)?)),
            sms::LayerChanged::ID => {
                let v = sms::LayerChanged.read(msg)?;
                self.layer = sms::Layer {
                    registered: Some(v.registered),
                    bearer: v.bearer,
                };
                self.changed.insert(sms::GetLayer::ID as u8);
                notify(Event::Layer(v));
            }
            sms::CallChanged::ID => notify(Event::Call(sms::CallChanged.read(msg)?.status)),
            sms::Submitted::ID => self.completed(id, sms::Submitted.read(msg)?, notify),
            sms::StoredSent::ID => self.completed(id, sms::StoredSent.read(msg)?, notify),
            sms::Acknowledged::ID => {
                let v = sms::Acknowledged.read(msg)?;
                let key = Key::new(id, v.token);
                if self.tracker.complete(key, v.result) {
                    let ticket = self
                        .ack
                        .take()
                        .ok_or(ServiceError::Unexpected(msg.header))?;
                    let status = if v.result == 0 {
                        Status::OK
                    } else {
                        Status::failure(v.result)
                    };
                    notify(Event::Acknowledged(
                        self.acknowledge(ticket, status, v.failure),
                    ));
                } else {
                    notify(Event::Stale(key));
                }
            }
            sms::Ready::ID => {
                let ready = sms::Ready.read(msg)?.ready;
                self.ready = Some(ready);
                self.changed.insert(sms::GetReady::ID as u8);
                notify(Event::Ready(ready));
            }
            sms::ChannelsChanged::ID => notify(Event::Broadcast(sms::ChannelsChanged.read(msg)?)),
            _ => notify(Event::Other(msg.header)),
        }
        Ok(())
    }
}
impl<const N: usize, T: AsMut<[u8]>, R: AsMut<[u8]>> Controller<Messages<N>, T, R> {
    /// Return a ticket from [`Delivery::Full`] to local storage. The caller
    /// must keep overflow tickets on the same port and preserve their order.
    pub fn admit<H: Diag + ?Sized>(&mut self, h: &H, ticket: Ticket) -> Result<Delivery> {
        self.live()?;
        self.device.current(ticket)?;
        if ticket.protocol > 1 {
            return Err(CONFIG);
        }
        let result = self.device.enqueue(ticket);
        self.refresh(h);
        Ok(result)
    }
    /// Publish one receipt without replacing a pending send. Returns `None`
    /// if the transport is blocked. Only a positive modem acknowledgement
    /// releases the ticket. Delivery failures are reported via the event handler.
    pub fn acknowledge<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        input: wms::Ack,
    ) -> Result<Option<Header>> {
        let ticket = self.checked(p, h)?.check(input)?;
        let mut scratch = [0; 32];
        let header = self.auxiliary(p, h, wms::Acknowledge, input, &mut scratch)?;
        if header.is_some() {
            self.device.side = Some(ticket);
        }
        Ok(header)
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn receipt_ownership_until_accepted() {
    let mut client = Messages::<1>::default();
    let first = Ticket {
        generation: client.generation,
        transaction: kani::any(),
        protocol: u8::from(kani::any::<bool>()),
        ims: kani::any(),
    };
    let second = Ticket {
        transaction: first.transaction.wrapping_add(1),
        ..first
    };
    assert_eq!(client.enqueue(first), Delivery::Queued(first));
    assert_eq!(client.enqueue(first), Delivery::Repeated(first));
    let failure = kani::any::<Option<u8>>();
    let result = client.acknowledge(first, Status::OK, failure);
    assert_eq!(result.accepted(), failure.is_none());
    if failure.is_none() {
        assert_eq!(client.enqueue(second), Delivery::Queued(second));
    } else {
        assert_eq!(client.enqueue(second), Delivery::Full(second));
        assert_eq!(client.tickets[0], Some(first));
    }
}

#[cfg(kani)]
#[kani::proof]
fn stale_receipt_ineligible_after_reset() {
    let mut c = Messages::<1> {
        generation: kani::any(),
        ..Messages::default()
    };
    let stale = Ticket {
        generation: c.generation,
        transaction: kani::any(),
        protocol: u8::from(kani::any::<bool>()),
        ims: kani::any(),
    };
    assert!(c.current(stale).is_ok());
    c.reset();
    let repeated = Ticket {
        generation: c.generation,
        ..stale
    };
    assert!(c.current(stale).is_err());
    assert!(c.current(repeated).is_ok());
    assert_ne!(repeated, stale);
}
