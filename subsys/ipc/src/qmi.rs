//! One QMI service bound to a packet endpoint.
//!
//! linux: drivers/soc/qcom/qmi_interface.c, qmi_txn_init,
//! qmi_send_request, qmi_handle_message and qmi_txn_wait.
//!
//! The transport owns service discovery, addressing and disconnection.
//! The caller must use the same peer for the lifetime of a transaction.
//! The channel owns a pair of packet buffers, one transaction number and
//! its publication state. Service-specific request and response codecs
//! remain in the client or the QMI specification crate.
//!
//! A send returning false has no effect. While blocked, one inbound
//! message can still be dispatched. A timeout or dropped future retains
//! the transaction. Resume with [`Channel::finish`] to avoid replay.
//! Clear a failed channel only after the previous service is quiescent.
//! Rebind before transaction number rollover if old replies can survive it.
pub mod radio;
use crate::{BusError, Packet};
use ::qmi::{HEADER, Header, Kind, Message, ServiceError, ServiceResult, Transactions};
use hw::{Bound, Diag, Sleep, lifecycle::enter, wait::Paced};
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// QMI service exchange.
        Exchange => "QMI service exchange",
    }
    /// Request errors.
    pub enum Invalid {
        /// No such transaction phase.
        State => "No such transaction phase",
        /// Insufficient QMI packet storage.
        Storage => "Insufficient QMI packet storage",
        /// Message builder rejected request.
        Encode(ServiceError) => "QMI request {:?}",
        /// Incorrect transaction or QMI message kind.
        Request => "Incorrect transaction or QMI message kind",
    }
    /// Device faults.
    pub enum Fault {
        /// Endpoint failure.
        Transport(hw::Kind) => "QMI transport {:?}",
        /// Packet exceeds receive storage.
        Length => "Packet exceeds receive storage",
        /// Malformed QMI message.
        Message(::qmi::Error) => "QMI message {:?}",
        /// Invalid typed service payload.
        Decode(ServiceError) => "QMI service fields {:?}",
    }
}

const STATE: Error = Error::Invalid(Invalid::State);
const STORAGE: Error = Error::Invalid(Invalid::Storage);
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No request outstanding.
    Idle,
    /// Encoded but unpublished.
    Queued,
    /// Request queued by the endpoint.
    Waiting,
    /// A matched reply is available.
    Replied,
    /// Endpoint state uncertain, reset after peer recovery.
    Failed,
}
hw::staged! {
    State {
        Idle => Configured,
        Queued => Configured,
        Waiting => Running,
        Replied => Running,
        Failed => Failed,
    }
}
/// Result of a bounded service step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// No incoming packet.
    Idle,
    /// Request could not be queued.
    Blocked,
    /// Request queued exactly once.
    Sent,
    /// Dispatched an indication, unmatched response or incoming request.
    Notice,
    /// A matched response is ready for completion.
    Reply,
}

/// Last transport phase of a transaction interrupted by endpoint loss.
/// None of these states requests a retry. Retain the caller's own
/// authorization and reconcile possible external effects before reuse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Interrupted {
    /// Still queued. The transport never accepted this request.
    Queued(Header),
    /// Publication itself failed. Delivery is unknown.
    Sending(Header),
    /// Accepted by the transport, awaiting the response.
    Waiting(Header),
    /// A response arrived but the service operation was not completed.
    Replied(Header),
}
impl Interrupted {
    /// Original request identity. No request or response bytes are retained.
    pub const fn request(self) -> Header {
        match self {
            Self::Queued(h) | Self::Sending(h) | Self::Waiting(h) | Self::Replied(h) => h,
        }
    }
    /// Whether execution by the service remains possible.
    pub const fn may_have_run(self) -> bool {
        !matches!(self, Self::Queued(_))
    }
}
// Only request headers can enter the channel. Retain their two variable
// fields and the interruption phase in the same space as the original
// header, including for single-digit packet capacities.
#[derive(Clone, Copy)]
enum Phase {
    Queued,
    Sending,
    Waiting,
    Replied,
}

#[derive(Clone, Copy)]
struct Pending {
    transaction: u16,
    id: u16,
    loss: Option<Phase>,
}
impl Pending {
    const fn new(req: Header) -> Self {
        Self {
            transaction: req.transaction,
            id: req.id,
            loss: None,
        }
    }
    const fn header(self) -> Header {
        Header::request(self.transaction, self.id)
    }
    fn lost(&mut self, state: State, sending: bool) {
        self.loss = Some(match state {
            State::Queued if !sending => Phase::Queued,
            State::Waiting => Phase::Waiting,
            State::Replied => Phase::Replied,
            _ => Phase::Sending,
        });
    }
    const fn interruption(self) -> Option<Interrupted> {
        let h = self.header();
        Some(match self.loss {
            Some(Phase::Queued) => Interrupted::Queued(h),
            Some(Phase::Sending) => Interrupted::Sending(h),
            Some(Phase::Waiting) => Interrupted::Waiting(h),
            Some(Phase::Replied) => Interrupted::Replied(h),
            None => return None,
        })
    }
}
fn request(bytes: &[u8], transaction: u16) -> Result<Header> {
    let msg = Message::parse(bytes)
        .map_err(|e| Error::Invalid(Invalid::Encode(ServiceError::Wire(e))))?;
    if msg.header.kind != Kind::Request || msg.header.transaction != transaction {
        return Err(Error::Invalid(Invalid::Request));
    }
    Ok(msg.header)
}
/// A serialized QMI exchange. The storage types can be arrays or
/// mutable slices. Keep the receive buffer large enough for all
/// indications as well as replies.
#[must_use]
pub struct Channel<T, R> {
    tx: T,
    rx: R,
    seq: Transactions,
    boot: crate::Binding,
    pending: Option<Pending>,
    state: State,
    len: usize,
}
impl<T: AsMut<[u8]>, R: AsMut<[u8]>> Channel<T, R> {
    /// Bind packet storage. No transport access.
    pub fn new(mut tx: T, mut rx: R) -> Result<Self> {
        if tx.as_mut().len() < HEADER || rx.as_mut().len() < HEADER {
            return Err(STORAGE);
        }
        Ok(Self {
            tx,
            rx,
            seq: Transactions::new(),
            boot: crate::Binding::new(),
            pending: None,
            state: State::Idle,
            len: 0,
        })
    }
    /// Bind this service to the transport on first use. A changed boot or
    /// generation support withdraws the endpoint before any transfer and
    /// preserves the unresolved transaction phase. Check before publishing
    /// a service-owned side packet or using a server socket on the same
    /// transport. Pass [Packet::generation] or [crate::Datagram::generation].
    /// [Self::step] checks its own transfers.
    /// Service loss within a boot requires explicit [Self::disconnect].
    pub fn verify_transport<H: Diag + ?Sized>(
        &mut self,
        generation: Option<u64>,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Failed {
            return Err(STATE);
        }
        if !self.boot.bind(generation) {
            self.disconnect(h);
            return Err(Error::Gone);
        }
        Ok(())
    }
    /// Current exchange phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Pending request header, including after a timeout.
    pub const fn pending(&self) -> Option<Header> {
        match self.pending {
            Some(p) => Some(p.header()),
            None => None,
        }
    }
    /// Publication phase preserved on transport failure or explicit
    /// withdrawal. Inspect before [Self::reset]. A queued request is
    /// the only phase known to have remained unpublished.
    pub const fn interruption(&self) -> Option<Interrupted> {
        match self.pending {
            Some(p) => p.interruption(),
            None => None,
        }
    }
    /// Revoke the current endpoint, scrub packet storage and retain
    /// only the unsettled header and publication phase. Repeated calls
    /// preserve the first loss. Use [Self::reset] only after draining
    /// or discarding the original endpoint.
    pub fn disconnect<H: Diag + ?Sized>(&mut self, h: &H) {
        self.lost(h, false);
    }
    fn lost<H: Diag + ?Sized>(&mut self, h: &H, sending: bool) {
        if self.state != State::Failed {
            if let Some(p) = &mut self.pending {
                p.lost(self.state, sending);
            }
            self.len = 0;
            self.erase();
            enter(h, &mut self.state, State::Failed);
        }
    }
    fn erase(&mut self) {
        self.tx.as_mut().fill(0);
        self.rx.as_mut().fill(0);
    }
    /// Allocate a transaction number for a service-owned side request,
    /// for example an indication ACK required while waiting for a command.
    /// The number skips the pending command even after wrap. Publish and
    /// match this request separately, using the notice callback for replies.
    /// The caller must retire it before allocating another side request or
    /// starting a new primary command.
    pub fn auxiliary(&mut self, id: u16) -> Header {
        let key = self.seq.request(id);
        if self
            .pending
            .is_some_and(|q| q.transaction == key.transaction)
        {
            self.seq.request(id)
        } else {
            key
        }
    }
    /// Return the storage. This cannot revoke a published request.
    pub fn into_buffers(self) -> (T, R) {
        (self.tx, self.rx)
    }
    fn clear<H: Diag + ?Sized>(&mut self, h: &H) {
        self.pending = None;
        self.len = 0;
        enter(h, &mut self.state, State::Idle);
    }
    /// Discard pending state after peer reset or transport quiescence.
    /// Preserve transaction numbering across rebinds.
    pub fn reset<H: Diag + ?Sized>(&mut self, h: &H) {
        self.boot.reset();
        self.erase();
        self.clear(h);
    }
    /// Cancel only an unpublished command.
    pub fn cancel_unsent<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Queued {
            return Err(STATE);
        }
        self.clear(h);
        Ok(())
    }
    /// Give up a published request without resending it. The service may
    /// have executed it. A subsequent late reply reaches the notice callback.
    pub fn abandon<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Header> {
        if self.state != State::Waiting {
            return Err(STATE);
        }
        let request = self.pending().ok_or(STATE)?;
        self.clear(h);
        Ok(request)
    }
    /// Encode one complete service request. The closure receives the
    /// destination and the next nonzero transaction number.
    pub fn begin<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        write: impl FnOnce(&mut [u8], u16) -> ServiceResult<usize>,
    ) -> Result<Header> {
        if self.state != State::Idle {
            return Err(STATE);
        }
        let transaction = self.seq.request(0).transaction;
        let dst = self.tx.as_mut();
        let n = write(dst, transaction).map_err(|e| Error::Invalid(Invalid::Encode(e)))?;
        let header = request(dst.get(..n).ok_or(STORAGE)?, transaction)?;
        self.len = n;
        self.pending = Some(Pending::new(header));
        enter(h, &mut self.state, State::Queued);
        Ok(header)
    }
    fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: impl BusError, sending: bool) -> Error {
        self.lost(h, sending);
        match e.bus_kind() {
            hw::Kind::Gone => Error::Gone,
            k => Error::Device(Fault::Transport(k)),
        }
    }
    /// Try a single publication or receive. While publication is blocked,
    /// drain one notice so a busy inbound stream cannot prevent progress.
    /// Only a response to a published request can complete the transaction.
    #[inline]
    pub fn step<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notices: &mut impl FnMut(Message<'_>),
    ) -> Result<Step> {
        self.verify_transport(p.generation(), h)?;
        match self.state {
            State::Failed => return Err(STATE),
            State::Replied => return Ok(Step::Reply),
            State::Queued => {
                let bytes = self.tx.as_mut().get(..self.len).ok_or(STORAGE)?;
                if p.try_send(bytes).map_err(|e| self.fail(h, e, true))? {
                    enter(h, &mut self.state, State::Waiting);
                    return Ok(Step::Sent);
                }
            }
            State::Waiting | State::Idle => {}
        }
        let Some(n) = p
            .try_recv(self.rx.as_mut())
            .map_err(|e| self.fail(h, e, false))?
        else {
            return Ok(if self.state == State::Queued {
                Step::Blocked
            } else {
                Step::Idle
            });
        };
        let raw = self
            .rx
            .as_mut()
            .get(..n)
            .ok_or(Error::Device(Fault::Length))?;
        let message = Message::parse(raw).map_err(|e| Error::Device(Fault::Message(e)))?;
        if self.state == State::Waiting
            && self
                .pending
                .is_some_and(|request| message.header.matches(request.header()))
        {
            self.len = n;
            enter(h, &mut self.state, State::Replied);
            return Ok(Step::Reply);
        }
        notices(message);
        Ok(Step::Notice)
    }
    /// Take the matched reply. The service codec must check its status.
    /// The returned message borrows the receive buffer.
    pub fn complete<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Message<'_>> {
        if self.state != State::Replied {
            return Err(STATE);
        }
        let n = self.len;
        self.clear(h);
        let bytes = self.rx.as_mut().get(..n).ok_or(STORAGE)?;
        Message::parse(bytes).map_err(|e| Error::Device(Fault::Message(e)))
    }
    /// Finish an exchange, retaining pending state on timeout.
    pub async fn finish<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        bound: Bound,
        notices: &mut impl FnMut(Message<'_>),
    ) -> Result<Message<'_>> {
        let header = self.pending().ok_or(STATE)?;
        let mut wait = Paced::start(h, Wait::Exchange, bound);
        loop {
            match self.step(p, h, notices)? {
                Step::Reply => return wait.ready(self.complete(h)),
                Step::Sent => {}
                Step::Idle | Step::Blocked | Step::Notice => {
                    wait.not_yet(header.transaction).await?;
                }
            }
        }
    }
    /// Begin and finish a request on the same bound packet endpoint.
    pub async fn call<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        bound: Bound,
        write: impl FnOnce(&mut [u8], u16) -> ServiceResult<usize>,
        notices: &mut impl FnMut(Message<'_>),
    ) -> Result<Message<'_>> {
        self.begin(h, write)?;
        self.finish(p, h, bound, notices).await
    }
}
