//! Scheduling one service and dispatching its asynchronous traffic.
use crate::{
    Error, Fault, Reply, Result, State, Step, Timeouts, Wait,
    error::{STATE, channel},
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, wait::Paced};
use ipc::{
    Packet,
    qmi::{State as Phase, radio::Client},
};
use qmi::{
    Header, Message, ServiceResult,
    radio::{Failure, Method},
};

/// Service identity and indication type.
pub trait Endpoint {
    /// QRTR service identifier.
    const SERVICE: u32;
    /// Notification valid only for the duration of its callback.
    type Event<'a>;
}
pub(crate) mod private {
    use super::{
        Bound, Endpoint, Failure, Header, Message, Method, Result, ServiceResult, Timeouts,
    };
    pub trait Service: Endpoint {
        fn reset(&mut self);
        fn observe(
            &mut self,
            message: Message<'_>,
            side: Option<Header>,
            notify: &mut impl FnMut(Self::Event<'_>),
        ) -> ServiceResult<()>;
        fn active(&self) -> bool {
            false
        }
        fn draining(&self, _timeouts: Timeouts) -> Option<Bound> {
            None
        }
        fn allows(&self, _id: u16) -> bool {
            true
        }
        fn before_send(&self, id: u16) -> Result<()> {
            if self.allows(id) {
                Ok(())
            } else {
                Err(crate::error::STATE)
            }
        }
        fn cancelled(&mut self, _id: u16) {}
        fn sent(&mut self, _request: Header) {}
        fn rejected(&mut self, _id: u16, _failure: Failure<'_>) -> Result<()> {
            Ok(())
        }
    }
    pub trait Operation<D>: Method {
        fn prepare(_d: &mut D, _input: Self::Input<'_>) -> Result<()> {
            Ok(())
        }
        fn commit(_d: &mut D, _out: &Self::Output<'_>) -> Result<()> {
            Ok(())
        }
        fn deadline(t: Timeouts) -> Bound {
            t.control
        }
    }
    macro_rules! simple {
        ($d:ty: $($m:ty),+ $(,)?) => {
            $(impl $crate::controller::private::Operation<$d> for $m {})+
        }
    }
    pub(crate) use simple;
}
/// A supported service. Only the drivers in this crate implement it.
pub trait Device: private::Service {}
impl<D: private::Service> Device for D {}
/// Operation supported by one service, with typed parameter and result schemas.
pub trait Command<D>: Method + private::Operation<D> {}
impl<D, M: private::Operation<D>> Command<D> for M {}

/// Discovery key for one service instance.
pub const fn address<D: Device>(version: u8, instance: u32) -> Option<qrtr::Service> {
    qrtr::Service::qmi(D::SERVICE, version, instance)
}

/// Convert a rejected response to an error when no refusal details are needed.
pub fn accepted<T>(reply: Reply<'_, T>) -> Result<T> {
    match reply {
        Reply::Success(v) => Ok(v),
        Reply::Rejected(f) => Err(Error::Device(Fault::Status(f.status))),
    }
}
/// One connected service client. Use a fresh endpoint after peer removal.
#[must_use]
pub struct Controller<D, T, R> {
    pub(crate) device: D,
    pub(crate) wire: Client<T, R>,
    timeouts: Timeouts,
    state: State,
    deferred: Option<Header>,
}
impl<D: Device, T: AsMut<[u8]>, R: AsMut<[u8]>> Controller<D, T, R> {
    /// Attach storage and service state without accessing the transport.
    pub fn new(device: D, tx: T, rx: R, timeouts: Timeouts) -> Result<Self> {
        Ok(Self {
            device,
            wire: Client::new(D::SERVICE, tx, rx).map_err(channel)?,
            timeouts,
            state: State::Attached,
            deferred: None,
        })
    }
    /// Controller lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last observed service state. Use [Self::checked] on a new lease.
    pub const fn device(&self) -> &D {
        &self.device
    }
    /// Confirm the transport boot before using a cached observation or
    /// completing a reply on a new lease. Call [Self::lost] on same-boot
    /// service withdrawal. The endpoint is untouched on mismatch.
    pub fn checked<P: Packet + ?Sized, H: Diag + ?Sized>(&mut self, p: &P, h: &H) -> Result<&D> {
        self.live()?;
        if let Err(e) = self.wire.verify_transport(p.generation(), h) {
            self.lost(h);
            return Err(channel(e));
        }
        Ok(&self.device)
    }
    /// Primary request, including an unpublished command.
    pub const fn pending(&self) -> Option<Header> {
        self.wire.pending()
    }
    /// Direct and side operations interrupted by loss of this service.
    /// Inspect before rebind. A failed publication might have reached
    /// the modem. No request data or live handles are retained.
    pub const fn interruption(&self) -> ipc::qmi::radio::Interruption {
        self.wire.interruption()
    }
    /// A direct response was received and its follow-up indication or
    /// transfer is still outstanding. If the service disconnects this
    /// retains the original header until rebind, independently of any
    /// other transaction in [Self::interruption].
    pub const fn deferred(&self) -> Option<Header> {
        self.deferred
    }
    /// Optional independently published request such as a delivery receipt.
    pub const fn side(&self) -> Option<Header> {
        self.wire.side()
    }
    /// Whether the primary request has reached the transport.
    pub const fn published(&self) -> bool {
        matches!(self.wire.state(), Phase::Waiting | Phase::Replied)
    }
    /// Erase packet storage after consuming any outstanding reply.
    pub fn clear(&mut self) -> Result<()> {
        self.wire.clear().map_err(channel)
    }
    /// Erase and recover the packet buffers. This cannot revoke published requests.
    /// Release service resources and detach the port before consuming the controller.
    pub fn into_buffers(mut self) -> (T, R) {
        self.device.reset();
        self.wire.into_buffers()
    }
    pub(crate) fn live(&self) -> Result<()> {
        if matches!(self.state, State::Attached | State::Ready | State::Active) {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    fn update<H: Diag + ?Sized>(state: &mut State, h: &H, d: &D, t: Timeouts, side: bool) {
        let next = if side || d.active() || d.draining(t).is_some() {
            State::Active
        } else {
            State::Ready
        };
        if next != *state {
            enter(h, state, next);
        }
    }
    pub(crate) fn refresh<H: Diag + ?Sized>(&mut self, h: &H) {
        if self.device.draining(self.timeouts).is_none() {
            self.deferred = None;
        }
        let busy = self.side().is_some() || self.published();
        Self::update(&mut self.state, h, &self.device, self.timeouts, busy);
    }
    /// Discard port-local state after a confirmed disconnect or peer reset.
    pub fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        self.wire.disconnect(h);
        self.device.reset();
        enter(h, &mut self.state, State::Failed);
    }
    /// Attach a fresh connection after disconnect or clean detach.
    pub fn rebind<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Failed | State::Stopped) {
            return Err(STATE);
        }
        self.wire.reset(h);
        self.deferred = None;
        self.device.reset();
        enter(h, &mut self.state, State::Attached);
        Ok(())
    }
    /// Detach an idle client, after closing any service-owned resources.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.live()?;
        if self.pending().is_some()
            || self.side().is_some()
            || self.device.active()
            || self.device.draining(self.timeouts).is_some()
        {
            return Err(STATE);
        }
        self.clear()?;
        self.deferred = None;
        self.device.reset();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Validate and encode one command. The caller may release the input after this returns.
    pub fn begin<M: Command<D>, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        m: M,
        input: M::Input<'_>,
    ) -> Result<Header> {
        self.live()?;
        if !self.device.allows(M::ID) {
            return Err(STATE);
        }
        let key = self.wire.begin(h, m, input).map_err(channel)?;
        if let Err(e) = M::prepare(&mut self.device, input) {
            self.wire.cancel_unsent(h).map_err(channel)?;
            return Err(e);
        }
        Ok(key)
    }
    /// Cancel a command before publication and erase its encoded bytes.
    pub fn cancel_unsent<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let id = self.pending().ok_or(STATE)?.id;
        self.wire.cancel_unsent(h).map_err(channel)?;
        self.device.cancelled(id);
        Ok(())
    }
    /// Service at most one transmission and one reception without waiting.
    /// A `Reply` stays in the receive buffer until completion. Dispatched
    /// indications and successfully published requests are erased immediately.
    pub fn step<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notify: &mut impl FnMut(D::Event<'_>),
    ) -> Result<Step> {
        self.live()?;
        let request = self.pending();
        if self.wire.state() == Phase::Queued {
            self.checked(p, h)?.before_send(request.ok_or(STATE)?.id)?;
        }
        let side = self.side();
        let result = self
            .wire
            .step(p, h, &mut |msg| self.device.observe(msg, side, notify));
        if self.wire.state() == Phase::Failed {
            self.lost(h);
        } else if side.is_some() && self.side().is_none() && result.is_err() {
            // A matched but undecodable auxiliary reply has consumed the
            // transaction. Replaying it could duplicate a delivery receipt.
            enter(h, &mut self.state, State::Uncertain);
        }
        let step = result.map_err(channel)?;
        if step == Step::Sent {
            self.device.sent(request.ok_or(STATE)?);
        }
        if matches!(step, Step::Sent | Step::Notice) {
            self.refresh(h);
        }
        Ok(step)
    }
    /// Consume the primary response. A refusal retains service-specific fields.
    /// A corrupt response retires its transaction and requires peer reconciliation.
    /// Stay on the lease that returned [Step::Reply] or call [Self::checked] first.
    pub fn complete<M: Command<D>, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        m: M,
    ) -> Result<Reply<'_, M::Output<'_>>> {
        self.live()?;
        let request = self.pending();
        let side = self.side().is_some();
        let reply = self.wire.complete(h, m).map_err(|e| {
            if matches!(e, ipc::qmi::Error::Device(_)) {
                enter(h, &mut self.state, State::Uncertain);
            }
            channel(e)
        })?;
        let result = match &reply {
            Reply::Success(out) => M::commit(&mut self.device, out),
            Reply::Rejected(failure) => self.device.rejected(M::ID, *failure),
        };
        if self.device.draining(self.timeouts).is_none() {
            self.deferred = None;
        } else if self.deferred.is_none() && result.is_ok() {
            self.deferred = request;
        }
        if let Err(e) = result {
            if matches!(e, Error::Device(Fault::Changed)) {
                Self::update(&mut self.state, h, &self.device, self.timeouts, side);
            } else {
                enter(h, &mut self.state, State::Uncertain);
            }
            return Err(e);
        }
        Self::update(&mut self.state, h, &self.device, self.timeouts, side);
        Ok(reply)
    }
    /// Wait for a published command or resume a cancelled wait without replay.
    pub async fn finish<M: Command<D>, P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        m: M,
        notify: &mut impl FnMut(D::Event<'_>),
    ) -> Result<Reply<'_, M::Output<'_>>> {
        let request = self.pending().filter(|k| k.id == M::ID).ok_or(STATE)?;
        let mut wait = Paced::start(h, Wait::Exchange, M::deadline(self.timeouts));
        loop {
            match self.step(p, h, notify)? {
                Step::Reply => return wait.ready(self.complete(h, m)),
                Step::Sent => (),
                _ => wait.not_yet(request.transaction).await?,
            }
        }
    }
    /// Schedule and wait for the direct response. Deferred events can arrive
    /// before or after that response. See [`Self::drain`] for the latter.
    pub async fn execute<M: Command<D>, P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        m: M,
        input: M::Input<'_>,
        notify: &mut impl FnMut(D::Event<'_>),
    ) -> Result<Reply<'_, M::Output<'_>>> {
        self.checked(p, h)?;
        self.begin(h, m, input)?;
        self.finish(p, h, m, notify).await
    }
    /// Wait for auxiliary replies and deferred completions. Examine the callback
    /// or service state for the result of each operation. Explicit close and
    /// acknowledgement commands remain the caller's responsibility.
    pub async fn drain<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notify: &mut impl FnMut(D::Event<'_>),
    ) -> Result<()> {
        self.checked(p, h)?;
        if self.pending().is_some() {
            return Err(STATE);
        }
        let limit = self.device.draining(self.timeouts);
        if limit.is_none() && self.side().is_none() {
            return Ok(());
        }
        let mut wait = Paced::start(h, Wait::Deferred, limit.unwrap_or(self.timeouts.control));
        loop {
            self.step(p, h, notify)?;
            if self.side().is_none() && self.device.draining(self.timeouts).is_none() {
                return wait.ready(Ok(()));
            }
            wait.not_yet(self.side().map_or(0, |key| key.transaction))
                .await?;
        }
    }
    pub(crate) fn auxiliary<M: Method, P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        m: M,
        input: M::Input<'_>,
        scratch: &mut [u8],
    ) -> Result<Option<Header>> {
        self.live()?;
        let result = self.wire.try_side(p, h, m, input, scratch);
        if self.wire.state() == Phase::Failed {
            self.lost(h);
        }
        let sent = result.map_err(channel)?;
        if sent.is_some() {
            Self::update(&mut self.state, h, &self.device, self.timeouts, true);
        }
        Ok(sent)
    }
}
