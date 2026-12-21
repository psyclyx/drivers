//! Connected service state and bounded dispatch.
use crate::{
    Error, Fault, Reply, Result, State, Step, Timeouts,
    error::{STATE, channel, frame},
};
use hw::{Bound, Diag, Sleep, wait::Paced};
use ipc::{
    Packet,
    qmi::{State as Phase, radio::Client},
};
use qmi::{
    Header, Message, ServiceResult, Status, dsd, qos,
    radio::{Failure, Method},
    wds,
};

/// One notification, borrowed only while its receive packet is current.
#[derive(Clone, Copy)]
pub enum Event<'a> {
    /// Current call state and termination details.
    Status(wds::LinkChange),
    /// Changed IP settings mask.
    Settings(wds::runtime::Changed),
    /// Bearer, statistics and flow events.
    Report(&'a wds::events::Report<'a>),
    /// Result of the asynchronous LTE attach action.
    Attach(wds::profile::Attached),
    /// Stored profile change.
    Profile(wds::profile::Changed),
    /// Reply to an abort side request.
    Abort(Status),
    /// QoS state for one flow.
    Flow(qos::Event),
    /// QoS capability on the current network.
    Network(bool),
    /// Available data systems in priority order.
    Systems(dsd::Systems<'a>),
    /// Other service traffic, including unmatched responses.
    Other(Message<'a>),
}

pub(crate) mod private {
    use super::{
        Bound, Diag, Event, Failure, Header, Message, Method, Result, ServiceResult, State,
        Timeouts,
    };
    pub trait Service {
        const SERVICE: u32;
        fn state(&self) -> State;
        fn set<H: Diag + ?Sized>(&mut self, h: &H, value: State);
        fn forget(&mut self);
        fn can_stop(&self) -> bool {
            true
        }
        fn published(&mut self) {}
        fn before_send(&self, _id: u16) -> Result<()> {
            Ok(())
        }
        fn rejected(&mut self, _id: u16, _failure: Failure<'_>) -> ServiceResult<()> {
            Ok(())
        }
        fn malformed<H: Diag + ?Sized>(&mut self, _h: &H, _id: u16) {}
        fn deadline(_id: u16, t: Timeouts) -> Bound {
            t.control
        }
        fn observe<H: Diag + ?Sized>(
            &mut self,
            h: &H,
            msg: Message<'_>,
            side: Option<Header>,
            notice: &mut impl FnMut(Event<'_>),
        ) -> ServiceResult<()>;
    }
    pub trait Operation<D>: Method {
        fn check(_device: &D, _input: Self::Input<'_>) -> Result<()> {
            Ok(())
        }
        fn queued(_device: &mut D, _input: Self::Input<'_>) {}
        fn commit<H: Diag + ?Sized>(
            _device: &mut D,
            _h: &H,
            _output: &Self::Output<'_>,
        ) -> Result<()> {
            Ok(())
        }
    }
}
/// Sealed state machine for one packet control service.
pub trait Device: private::Service {}
impl<D: private::Service> Device for D {}
/// A method with validated inputs and completion rules for this service.
pub trait Command<D>: Method + private::Operation<D> {}
impl<D, M: private::Operation<D>> Command<D> for M {}

/// One WDS, QoS or DSD service with owned packet storage.
#[must_use]
pub struct Controller<D, T, R> {
    pub(crate) device: D,
    pub(crate) wire: Client<T, R>,
    timeouts: Timeouts,
}
impl<D: Device, T: AsMut<[u8]>, R: AsMut<[u8]>> Controller<D, T, R> {
    /// Supply service state, packet buffers and command bounds.
    pub fn new(device: D, tx: T, rx: R, timeouts: Timeouts) -> Result<Self> {
        Ok(Self {
            device,
            wire: Client::new(D::SERVICE, tx, rx).map_err(channel)?,
            timeouts,
        })
    }
    /// QRTR service discovery key. Version and instance come from firmware.
    pub const fn address(version: u8, instance: u32) -> Option<qrtr::Service> {
        qrtr::Service::qmi(D::SERVICE, version, instance)
    }
    /// Current lifecycle state.
    pub fn state(&self) -> State {
        self.device.state()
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
    /// Primary transaction, including after cancellation of its future.
    pub const fn pending(&self) -> Option<Header> {
        self.wire.pending()
    }
    /// Direct and side operations interrupted by loss of this service.
    /// Inspect before rebind. A failed publication might have reached
    /// the modem. No request data or live packet handles are retained.
    pub const fn interruption(&self) -> ipc::qmi::radio::Interruption {
        self.wire.interruption()
    }
    /// Auxiliary transaction awaiting a response.
    pub const fn side(&self) -> Option<Header> {
        self.wire.side()
    }
    /// Zero both packet buffers after consuming private reply fields.
    pub fn clear(&mut self) -> Result<()> {
        self.wire.clear().map_err(channel)
    }
    /// Release the zeroed packet buffers after quiescing the peer.
    pub fn into_buffers(self) -> (T, R) {
        self.wire.into_buffers()
    }
    /// Revoke all service state following a remote restart.
    pub fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        self.wire.disconnect(h);
        self.device.forget();
        self.device.set(h, State::Failed);
    }
    /// Attach to a fresh endpoint after the previous peer was quiesced.
    pub fn rebind<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state(), State::Failed | State::Stopped) {
            return Err(STATE);
        }
        self.wire.reset(h);
        self.device.forget();
        self.device.set(h, State::Attached);
        Ok(())
    }
    /// Stop local service after primary and side transactions have drained.
    /// An active packet session must be deactivated first.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if matches!(
            self.state(),
            State::Failed | State::Stopped | State::Uncertain
        ) || self.pending().is_some()
            || self.side().is_some()
            || !self.device.can_stop()
        {
            return Err(STATE);
        }
        self.clear()?;
        self.device.forget();
        self.device.set(h, State::Stopped);
        Ok(())
    }
    fn live(&self) -> Result<()> {
        if matches!(
            self.state(),
            State::Failed | State::Stopped | State::Uncertain
        ) {
            return Err(STATE);
        }
        Ok(())
    }
    /// Validate and encode a service operation. This does not publish it.
    pub fn begin<M: Command<D>, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        m: M,
        input: M::Input<'_>,
    ) -> Result<Header> {
        self.live()?;
        M::check(&self.device, input)?;
        let header = self.wire.begin(h, m, input).map_err(channel)?;
        M::queued(&mut self.device, input);
        Ok(header)
    }
    /// Discard only an unpublished operation.
    pub fn cancel_unsent<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.wire.cancel_unsent(h).map_err(channel)
    }
    /// Try one send or receive. May be used to poll indications while idle.
    /// A `Reply` is retained until [`Self::complete`].
    pub fn step<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notice: &mut impl FnMut(Event<'_>),
    ) -> Result<Step> {
        self.live()?;
        if self.wire.state() == Phase::Queued {
            let id = self.pending().ok_or(STATE)?.id;
            self.checked(p, h)?.before_send(id)?;
        }
        let side = self.side();
        let step = self
            .wire
            .step(p, h, &mut |msg| self.device.observe(h, msg, side, notice));
        if self.wire.state() == Phase::Failed {
            self.lost(h);
        }
        let step = step.map_err(channel)?;
        if step == Step::Sent {
            self.device.published();
        }
        Ok(step)
    }
    /// Decode a successful or rejected response. A rejected command is
    /// distinct from transport failure. Its detail fields borrow this client.
    /// Stay on the lease that returned [Step::Reply] or call [Self::checked] first.
    pub fn complete<M: Command<D>, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        m: M,
    ) -> Result<Reply<'_, M::Output<'_>>> {
        self.live()?;
        let reply = self.wire.complete(h, m).map_err(|e| {
            if matches!(e, ipc::qmi::Error::Device(_)) {
                self.device.malformed(h, M::ID);
            }
            channel(e)
        })?;
        match &reply {
            Reply::Success(out) => M::commit(&mut self.device, h, out)?,
            Reply::Rejected(f) => self.device.rejected(M::ID, *f).map_err(frame)?,
        }
        Ok(reply)
    }
    /// Finish a pending command without publishing it a second time.
    pub async fn finish<M: Command<D>, P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        m: M,
        notice: &mut impl FnMut(Event<'_>),
    ) -> Result<Reply<'_, M::Output<'_>>> {
        let req = self.pending().ok_or(STATE)?;
        if req.id != M::ID {
            return Err(STATE);
        }
        let mut wait = Paced::start(h, crate::Wait::Exchange, D::deadline(M::ID, self.timeouts));
        loop {
            match self.step(p, h, notice)? {
                Step::Reply => return wait.ready(self.complete(h, m)),
                Step::Sent => (),
                _ => wait.not_yet(req.transaction).await?,
            }
        }
    }
    /// Begin and finish a typed command on the same service endpoint.
    pub async fn execute<M: Command<D>, P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        m: M,
        input: M::Input<'_>,
        notice: &mut impl FnMut(Event<'_>),
    ) -> Result<Reply<'_, M::Output<'_>>> {
        self.checked(p, h)?;
        self.begin(h, m, input)?;
        self.finish(p, h, m, notice).await
    }
}
pub(crate) fn accepted<T>(reply: Reply<'_, T>) -> Result<T> {
    match reply {
        Reply::Success(r) => Ok(r),
        Reply::Rejected(f) => Err(Error::Device(Fault::Status(f.status))),
    }
}
