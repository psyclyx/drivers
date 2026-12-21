//! Serialized typed QMI commands with one optional side exchange.
//!
//! Bind each client to one discovered service. A `Method` selects the
//! input and output schemas. Notifications and unmatched responses go to
//! the service driver in delivery order. The driver also handles the
//! response to a side command, for example an abort or indication ACK.
//! Service-specific state and policy stay with that driver.
use super::{Channel, Error, Fault, Invalid, Result, STATE, State, Step, Wait};
use crate::Packet;
use ::qmi::{
    Header, Message, ServiceError, ServiceResult,
    radio::{Method, Reply},
};
use hw::{Bound, Diag, Sleep, wait::Paced};

const WRONG: Error = Error::Invalid(Invalid::Request);
fn decode(e: ServiceError) -> Error {
    Error::Device(Fault::Decode(e))
}

fn encode<M: Method>(dst: &mut [u8], tx: u16, m: M, input: M::Input<'_>) -> ServiceResult<usize> {
    let len = m.write(dst, tx, input)?;
    let bytes = dst.get(..len).ok_or(::qmi::Error::Space)?;
    let header = Message::parse(bytes)?.header;
    if header != Header::request(tx, M::ID) {
        return Err(ServiceError::Unexpected(header));
    }
    Ok(len)
}

pub use super::Interrupted;

/// Primary and side operations interrupted on a single connection.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Interruption {
    /// Primary operation, if any.
    pub primary: Option<Interrupted>,
    /// Independent auxiliary operation, if any.
    pub side: Option<Interrupted>,
}
impl Interruption {
    const NONE: Self = Self {
        primary: None,
        side: None,
    };
}

/// One service endpoint, with ownership and retention as for [`Channel`].
/// Use [`Self::clear`] after consuming a reply containing private data.
#[must_use]
pub struct Client<T, R> {
    service: u32,
    link: Channel<T, R>,
    side: Option<Header>,
    interruption: Interruption,
}
impl<T: AsMut<[u8]>, R: AsMut<[u8]>> Client<T, R> {
    /// Supply the QRTR service ID and caller-owned packet storage.
    pub fn new(service: u32, tx: T, rx: R) -> Result<Self> {
        Ok(Self {
            service,
            link: Channel::new(tx, rx)?,
            side: None,
            interruption: Interruption::NONE,
        })
    }
    /// Service identifier.
    pub const fn service(&self) -> u32 {
        self.service
    }
    /// Phase of the primary command.
    pub const fn state(&self) -> State {
        self.link.state()
    }
    /// Pending primary request, retained across cancellation.
    pub const fn pending(&self) -> Option<Header> {
        self.link.pending()
    }
    /// Outstanding auxiliary request. Match it in the notice handler.
    pub const fn side(&self) -> Option<Header> {
        self.side
    }
    /// Fill both packet buffers with zeroes when neither holds pending data.
    /// The caller remains responsible for any other copies.
    pub fn clear(&mut self) -> Result<()> {
        if self.state() != State::Idle {
            return Err(STATE);
        }
        self.link.erase();
        Ok(())
    }

    /// Last interruption, available until [Self::reset]. A failed send
    /// can leave the remote effect unknown. Only headers are retained.
    pub const fn interruption(&self) -> Interruption {
        self.interruption
    }
    /// Verify the transport boot before returning a cached completion or
    /// using service state without a transfer. Pass [Packet::generation].
    /// The first mismatch retires both operations, preserving their
    /// publication phases until [Self::reset]. As with [Self::step], a
    /// service withdrawn within the same boot needs [Self::disconnect].
    pub fn verify_transport<H: Diag + ?Sized>(
        &mut self,
        generation: Option<u64>,
        h: &H,
    ) -> Result<()> {
        if self.state() == State::Failed {
            return Err(STATE);
        }
        let result = self.link.verify_transport(generation, h);
        if self.state() == State::Failed {
            self.detach(self.side.map(Interrupted::Waiting));
        }
        result
    }
    /// Revoke the binding on an explicit disconnect. A transport error
    /// does this automatically. Erase packet storage and retain only
    /// the publication phases of unsettled requests. Repeated calls
    /// preserve the first loss until the binding is reset.
    pub fn disconnect<H: Diag + ?Sized>(&mut self, h: &H) {
        if self.state() != State::Failed {
            self.link.disconnect(h);
            self.detach(self.side.map(Interrupted::Waiting));
        }
    }
    fn detach(&mut self, side: Option<Interrupted>) {
        self.interruption = Interruption {
            primary: self.link.interruption(),
            side,
        };
        self.link.pending = None;
        self.side = None;
    }
    /// Discard state only after the old connection has been quiesced.
    pub fn reset<H: Diag + ?Sized>(&mut self, h: &H) {
        self.link.reset(h);
        self.interruption = Interruption::NONE;
        self.side = None;
    }
    /// Release both buffers with zeroed contents. As for [`Channel`],
    /// dropping the client cannot revoke a published request.
    pub fn into_buffers(mut self) -> (T, R) {
        self.link.erase();
        self.link.into_buffers()
    }
    /// Prepare one primary command. A side reply must be drained first.
    pub fn begin<M: Method, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        m: M,
        input: M::Input<'_>,
    ) -> Result<Header> {
        if M::SERVICE != self.service {
            return Err(WRONG);
        }
        if self.side.is_some() {
            return Err(STATE);
        }
        self.clear()?;
        let res = self.link.begin(h, |dst, tx| encode(dst, tx, m, input));
        if res.is_err() {
            self.link.tx.as_mut().fill(0);
        }
        res
    }
    /// Cancel an unpublished request and clear its encoded bytes.
    pub fn cancel_unsent<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.link.cancel_unsent(h)?;
        self.clear()
    }
    /// Try to publish an independent command without displacing the primary
    /// transaction. Returns `None` if blocked. Caller scratch is zeroed
    /// after the attempt. Its response will arrive via [`Self::step`] or
    /// [`Self::finish`], including if it follows the main reply.
    pub fn try_side<M: Method, P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        m: M,
        input: M::Input<'_>,
        scratch: &mut [u8],
    ) -> Result<Option<Header>> {
        if M::SERVICE != self.service {
            scratch.fill(0);
            return Err(WRONG);
        }
        // A busy slot and a saved reply both belong to the previous lease.
        // Retire them on a peer restart even when we cannot send.
        if let Err(error) = self.verify_transport(p.generation(), h) {
            scratch.fill(0);
            return Err(error);
        }
        if self.side.is_some() || self.state() == State::Replied {
            scratch.fill(0);
            return Err(STATE);
        }
        let header = self.link.auxiliary(M::ID);
        let result = encode(scratch, header.transaction, m, input)
            .map_err(|e| Error::Invalid(Invalid::Encode(e)))
            .and_then(|n| scratch.get(..n).ok_or(WRONG))
            .and_then(|bytes| p.try_send(bytes).map_err(|e| self.link.fail(h, e, false)));
        scratch.fill(0);
        if self.state() == State::Failed {
            self.detach(Some(Interrupted::Sending(header)));
        }
        if result? {
            self.side = Some(header);
        }
        Ok(self.side)
    }
    /// One nonblocking step. Notices borrow the receive packet only
    /// during the callback. A malformed notice leaves a pending command
    /// intact. A matched side reply retires that request before dispatch.
    pub fn step<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notice: &mut impl FnMut(Message<'_>) -> ServiceResult<()>,
    ) -> Result<Step> {
        let mut handled = Ok(());
        let previous = self.state();
        let result = self.link.step(p, h, &mut |msg| {
            if self.side.is_some_and(|key| msg.header.matches(key)) {
                self.side = None;
            }
            handled = notice(msg);
        });
        if self.state() == State::Failed {
            if previous != State::Failed {
                self.detach(self.side.map(Interrupted::Waiting));
            }
        } else if result == Ok(Step::Sent) {
            self.link.tx.as_mut().fill(0);
        } else if result == Ok(Step::Notice) || result.is_err() {
            self.link.rx.as_mut().fill(0);
        }
        handled.map_err(decode)?;
        result
    }
    fn check<M: Method>(&self, _: M) -> Result<Header> {
        let req = self.pending().ok_or(STATE)?;
        if M::SERVICE != self.service || M::ID != req.id {
            return Err(WRONG);
        }
        Ok(req)
    }
    /// Consume the correlated response for service-specific dispatch.
    /// The caller must still check the common status and field schema.
    /// This supports services where a second indication completes the
    /// operation after its immediate acknowledgement. Use [`Self::clear`]
    /// when the response bytes are no longer needed.
    pub fn complete_message<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Message<'_>> {
        self.link.complete(h)
    }
    /// Consume and decode the matched reply once. A malformed reply
    /// retires the request. Reconcile service state before further changes.
    pub fn complete<M: Method, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        m: M,
    ) -> Result<Reply<'_, M::Output<'_>>> {
        self.check(m)?;
        m.reply(self.complete_message(h)?).map_err(decode)
    }
    /// Finish or resume the primary exchange with a bounded wait.
    pub async fn finish<M: Method, P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        bound: Bound,
        m: M,
        notice: &mut impl FnMut(Message<'_>) -> ServiceResult<()>,
    ) -> Result<Reply<'_, M::Output<'_>>> {
        let req = self.check(m)?;
        let mut wait = Paced::start(h, Wait::Exchange, bound);
        loop {
            match self.step(p, h, notice)? {
                Step::Reply => return wait.ready(self.complete(h, m)),
                Step::Sent => (),
                _ => wait.not_yet(req.transaction).await?,
            }
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn interruption_preserves_unsettled_requests() {
    let req = Header::request(kani::any(), kani::any());
    let aux = Header::request(kani::any(), kani::any());
    let phase = match kani::any::<u8>() {
        0 => State::Queued,
        1 => State::Replied,
        _ => State::Waiting,
    };
    let side = kani::any::<bool>().then_some(aux);
    let send_failed = kani::any::<bool>() && phase == State::Queued;
    let mut pending = super::Pending::new(req);
    pending.lost(phase, send_failed);
    let lost = Interruption {
        primary: pending.interruption(),
        side: side.map(Interrupted::Waiting),
    };
    let p = lost.primary.unwrap();
    assert_eq!(p.request(), req);
    assert_eq!(p.may_have_run(), phase != State::Queued || send_failed);
    assert_eq!(lost.side.map(Interrupted::request), side);
    assert!(lost.side.is_none_or(Interrupted::may_have_run));
}
