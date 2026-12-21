//! Two-phase commands, asynchronous events and recovery.
use crate::{
    Command, Device, Error, Event, Fault, Invalid, Result, State, Timeouts, Wait,
    device::Action,
    error::{STATE, channel, frame},
};
use hw::{Diag, Sleep, lifecycle::enter, wait::Paced};
use ipc::{
    Packet,
    qmi::{State as Phase, Step as Wire, radio::Client},
};
use qmi::{Header, Kind, Message, ServiceResult, Status, loc};

/// Result of one transport opportunity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// No packet waiting.
    Idle,
    /// Command unpublished, transmit port full.
    Blocked,
    /// Command accepted by the transport exactly once.
    Sent,
    /// Unsolicited packet dispatched.
    Notice,
    /// Positive acknowledgement, waiting for firmware completion.
    Accepted,
    /// Firmware completion arrived before the acknowledgement.
    Early,
    /// Terminal result available, including negative acknowledgements.
    Reply,
}

#[derive(Clone, Copy)]
struct Saved {
    header: Header,
    len: usize,
}
impl Saved {
    fn copy(m: Message<'_>, dst: &mut [u8]) -> ServiceResult<Self> {
        let len = m.payload.len();
        dst.get_mut(..len)
            .ok_or(qmi::Error::Space)?
            .copy_from_slice(m.payload);
        Ok(Self {
            header: m.header,
            len,
        })
    }
    fn view(self, src: &[u8]) -> Result<Message<'_>> {
        let payload = src
            .get(..self.len)
            .ok_or(Error::Invalid(Invalid::Storage))?;
        Ok(Message {
            header: self.header,
            payload,
        })
    }
}
#[derive(Clone, Copy)]
struct Pending {
    request: Header,
    deferred: bool,
    ack: Option<Status>,
    answer: Option<Saved>,
}
impl Pending {
    fn ready(self) -> bool {
        self.ack
            .is_some_and(|a| !a.is_ok() || self.answer.is_some())
    }
    fn accept(&mut self, m: Message<'_>, dst: &mut [u8]) -> ServiceResult<()> {
        let status = m.status()?;
        if self.deferred && status.is_ok() {
            m.validate(&[qmi::RESPONSE], &[])?;
        } else {
            self.answer = Some(Saved::copy(m, dst)?);
        }
        self.ack = Some(status);
        Ok(())
    }
}
/// A single location service endpoint with caller-owned packet buffers.
/// The completion buffer retains a deferred payload independently of
/// the receive buffer, including when an indication arrives first.
#[must_use]
pub struct Controller<T, R, C> {
    wire: Client<T, R>,
    scratch: C,
    pending: Option<Pending>,
    deferred: Option<Header>,
    device: Device,
    timeouts: Timeouts,
}

impl<T: AsMut<[u8]>, R: AsMut<[u8]>, C: AsMut<[u8]>> Controller<T, R, C> {
    /// Bind one service endpoint. The completion store must hold a
    /// maximum receive payload, excluding the seven-byte QMI header.
    pub fn new(tx: T, mut rx: R, mut completion: C, timeouts: Timeouts) -> Result<Self> {
        if completion.as_mut().len() < rx.as_mut().len().saturating_sub(qmi::HEADER) {
            return Err(Error::Invalid(Invalid::Storage));
        }
        let mut wire = Client::new(loc::SERVICE, tx, rx).map_err(channel)?;
        wire.clear().map_err(channel)?;
        completion.as_mut().fill(0);
        Ok(Self {
            wire,
            scratch: completion,
            pending: None,
            deferred: None,
            device: Device::new(),
            timeouts,
        })
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.device.state
    }
    /// Last observed service state. Use [Self::checked] on a new lease.
    pub const fn device(&self) -> &Device {
        &self.device
    }
    /// Bind or verify the endpoint before consulting acknowledged sessions,
    /// engine power or cached results. A changed boot revokes this client.
    /// Call [Self::lost] on service withdrawal within the same boot.
    pub fn checked<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &P,
        h: &H,
    ) -> Result<&Device> {
        self.live()?;
        if let Err(e) = self.wire.verify_transport(p.generation(), h) {
            self.lost(h);
            return Err(channel(e));
        }
        Ok(&self.device)
    }
    /// Original transaction, even when only the completion is pending.
    pub const fn pending(&self) -> Option<Header> {
        if let Some(p) = self.pending {
            Some(p.request)
        } else {
            None
        }
    }
    fn live(&self) -> Result<()> {
        if matches!(
            self.state(),
            State::Uncertain | State::Failed | State::Stopped
        ) {
            Err(STATE)
        } else {
            Ok(())
        }
    }
    /// Erase all packet storage when there is no in-flight operation.
    pub fn clear(&mut self) -> Result<()> {
        if self.pending.is_some() {
            return Err(STATE);
        }
        self.wire.clear().map_err(channel)?;
        self.scratch.as_mut().fill(0);
        Ok(())
    }
    /// Release cleared storage after quiescing the connection.
    pub fn into_buffers(mut self) -> (T, R, C) {
        let (tx, rx) = self.wire.into_buffers();
        self.scratch.as_mut().fill(0);
        (tx, rx, self.scratch)
    }
    /// Publication phase lost at the most recent disconnect, including
    /// commands acknowledged but still awaiting a firmware indication.
    /// Inspect before calling [Self::rebind]. No payload is retained.
    pub const fn interruption(&self) -> Option<ipc::qmi::radio::Interrupted> {
        match self.deferred {
            Some(h) => Some(ipc::qmi::radio::Interrupted::Replied(h)),
            None => self.wire.interruption().primary,
        }
    }
    /// Revoke local state when a peer or its transport disappears.
    pub fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        if self.state() != State::Failed {
            self.deferred = self.pending.filter(|p| p.ack.is_some()).map(|p| p.request);
        }
        self.wire.disconnect(h);
        self.pending = None;
        self.scratch.as_mut().fill(0);
        self.device.reset(h, State::Failed);
    }
    /// Start with a fresh service port after the previous one is quiescent.
    pub fn rebind<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(
            self.state(),
            State::Uncertain | State::Failed | State::Stopped
        ) {
            return Err(STATE);
        }
        self.wire.reset(h);
        self.deferred = None;
        self.pending = None;
        self.scratch.as_mut().fill(0);
        self.device.reset(h, State::Attached);
        Ok(())
    }
    /// Unbind after ending any active sessions and releasing batch storage.
    /// The host removes any outstanding regions and closes the QRTR port.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.live()?;
        if self.device.active() || self.device.batch.capacity != 0 {
            return Err(STATE);
        }
        self.clear()?;
        self.device.reset(h, State::Stopped);
        Ok(())
    }

    /// Encode one request without sending. A second request cannot begin
    /// while either phase of its predecessor is outstanding.
    pub fn begin<M: Command, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        m: M,
        input: M::Input<'_>,
    ) -> Result<Header> {
        self.live()?;
        self.clear()?;
        self.device.action = Action::Plain;
        self.device.ended = false;
        M::prepare(&mut self.device, input)?;
        let request = self.wire.begin(h, m, input).map_err(channel)?;
        self.pending = Some(Pending {
            request,
            deferred: M::DEFERRED,
            ack: None,
            answer: None,
        });
        Ok(request)
    }
    /// Cancel only a command that the transport has never accepted.
    pub fn cancel_unsent<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.wire.cancel_unsent(h).map_err(channel)?;
        self.pending = None;
        self.device.action = Action::Plain;
        Ok(())
    }
    /// Try one send or receive. Drain events even while idle. A terminal
    /// reply stays available until consumed by [`Self::complete`].
    pub fn step<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notify: &mut impl FnMut(Event<'_>),
    ) -> Result<Step> {
        self.live()?;
        if self.pending.is_some_and(Pending::ready) {
            // Both messages may already have left the wire channel.
            self.checked(p, h)?;
            return Ok(Step::Reply);
        }
        if self.wire.state() == Phase::Queued {
            self.checked(p, h)?.before_send()?;
        }
        let mut collected = false;
        let wire = self.wire.step(p, h, &mut |msg| {
            if let Some(cmd) = &mut self.pending
                && cmd.deferred
                && cmd.answer.is_none()
                && self.device.sent.is_some()
                && msg.header.kind == Kind::Indication
                && msg.header.id == cmd.request.id
                && self.device.action.matches(msg)?
            {
                cmd.answer = Some(Saved::copy(msg, self.scratch.as_mut())?);
                collected = true;
                return Ok(());
            }
            self.device.observe(h, msg, notify)
        });
        if self.wire.state() == Phase::Failed {
            self.lost(h);
        }
        match wire.map_err(channel)? {
            Wire::Blocked => Ok(Step::Blocked),
            Wire::Sent => {
                self.device.sent = self.pending();
                Ok(Step::Sent)
            }
            Wire::Idle => Ok(Step::Idle),
            Wire::Notice if collected => Ok(if self.pending.is_some_and(Pending::ready) {
                Step::Reply
            } else {
                Step::Early
            }),
            Wire::Notice => Ok(Step::Notice),
            Wire::Reply => {
                let cmd = self.pending.as_mut().ok_or(STATE)?;
                let result = self
                    .wire
                    .complete_message(h)
                    .map_err(channel)
                    .and_then(|m| cmd.accept(m, self.scratch.as_mut()).map_err(frame));
                self.wire.clear().map_err(channel)?;
                if let Err(e) = result {
                    self.pending = None;
                    self.scratch.as_mut().fill(0);
                    enter(h, &mut self.device.state, State::Uncertain);
                    return Err(e);
                }
                Ok(if cmd.ready() {
                    Step::Reply
                } else {
                    Step::Accepted
                })
            }
        }
    }
    /// Wait for one meaningful transport step. This is also the idle
    /// receive path when the host chooses polling over interrupt delivery.
    pub async fn wait<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        bound: hw::Bound,
        notice: &mut impl FnMut(Event<'_>),
    ) -> Result<Step> {
        let mut wait = Paced::start(h, Wait::Exchange, bound);
        loop {
            match self.step(p, h, notice)? {
                Step::Idle | Step::Blocked => wait.not_yet_unread().await?,
                step => return wait.ready(Ok(step)),
            }
        }
    }
    /// Verify the current endpoint before consuming a saved terminal reply.
    /// Use this when [Self::step] returned [Step::Reply] on a prior lease.
    pub fn complete_checked<M: Command, P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &P,
        h: &H,
        m: M,
    ) -> Result<M::Answer<'_>> {
        self.checked(p, h)?;
        self.complete(h, m)
    }
    /// Decode and retire exactly one terminal reply. Results borrow the
    /// completion store. A malformed matched reply requires reconciliation
    /// with a fresh endpoint. Explicit firmware errors leave the prior state.
    /// Stay on the lease that returned [Step::Reply] or use [Self::complete_checked].
    pub fn complete<M: Command, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        _m: M,
    ) -> Result<M::Answer<'_>> {
        self.live()?;
        let pending = self
            .pending
            .filter(|p| p.request.id == M::ID && p.ready())
            .ok_or(STATE)?;
        let msg = pending.answer.ok_or(STATE)?.view(self.scratch.as_mut())?;
        self.pending = None;
        self.device.sent = None;
        let status = pending.ack.ok_or(STATE)?;
        let answer = if status.is_ok() {
            M::decode(&mut self.device, msg)
        } else {
            Err(Error::Device(Fault::Status(status)))
        };
        match &answer {
            Ok(_) => self.device.commit(M::ID),
            Err(Error::Device(Fault::Status(_) | Fault::Completion(_))) => (),
            Err(_) => enter(h, &mut self.device.state, State::Uncertain),
        }
        self.device.action = Action::Plain;
        if self.device.state != State::Uncertain {
            self.device.settle(h);
        }
        answer
    }

    /// Resume an existing request. Cancellation and timeout preserve both
    /// the publication state and any early completion.
    pub async fn finish<M: Command, P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        m: M,
        notice: &mut impl FnMut(Event<'_>),
    ) -> Result<M::Answer<'_>> {
        let header = self.pending().filter(|v| v.id == M::ID).ok_or(STATE)?;
        let mut wait = Paced::start(h, Wait::Exchange, self.timeouts.exchange);
        loop {
            match self.step(p, h, notice)? {
                Step::Reply => return wait.ready(self.complete(h, m)),
                Step::Sent | Step::Accepted | Step::Early => (),
                _ => wait.not_yet(header.transaction).await?,
            }
        }
    }
    /// Begin and complete one typed operation.
    pub async fn execute<M: Command, P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        m: M,
        input: M::Input<'_>,
        notice: &mut impl FnMut(Event<'_>),
    ) -> Result<M::Answer<'_>> {
        self.checked(p, h)?;
        self.begin(h, m, input)?;
        self.finish(p, h, m, notice).await
    }
}

#[cfg(kani)]
#[kani::proof]
fn two_phase_completion() {
    let status = if kani::any::<bool>() {
        Some(Status {
            result: kani::any(),
            error: kani::any(),
        })
    } else {
        None
    };
    let answer = kani::any::<bool>().then_some(Saved {
        header: Header::indication(0x4a),
        len: 7,
    });
    let req = Pending {
        request: Header::request(5, 0x4a),
        deferred: true,
        ack: status,
        answer,
    };
    if req.ready() {
        let ack = req.ack.unwrap();
        assert!(!ack.is_ok() || answer.is_some());
    } else {
        assert!(status.is_none() || (answer.is_none() && status.unwrap().is_ok()));
    }
}
