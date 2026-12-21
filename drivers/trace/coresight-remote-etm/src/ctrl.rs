//! Connection tracking and one recoverable SET_ETM transaction.
use crate::{Error, Fault, Invalid, Result, error::channel};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms};
use ipc::{
    Packet,
    qmi::{Channel, State as Phase, Step},
};
use qmi::{
    Message,
    coresight::{self, SetEtm},
};
use qrtr::{Server, Service};

/// linux: coresight-qmi.h TIMEOUT_MS. Poll at 1 ms on a sleeping host.
pub const LINUX: Bound = Bound::new(ms(5000), ms(1));
/// Exact lookup key for one service instance.
pub const fn service(instance: u32) -> Result<Service> {
    match Service::qmi(coresight::SERVICE, coresight::VERSION, instance) {
        Some(s) => Ok(s),
        None => Err(Error::Invalid(Invalid::Instance(instance))),
    }
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No service bound, no output owned.
    Detached,
    /// Connected and ready.
    Idle,
    /// Transaction outstanding.
    Changing,
    /// Firmware accepted enable.
    Running,
    /// Firmware disabled output for suspend.
    Suspended,
    /// A potentially active source requires confirmed stop.
    Unknown,
    /// Output released.
    Stopped,
}
hw::staged! {
    State {
        Detached => Attached,
        Idle => Configured,
        Changing => Handoff,
        Running => Running,
        Suspended => Configured,
        Unknown => Failed,
        Stopped => Stopped,
    }
}
/// Remote output request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Enable for a new trace path.
    Start,
    /// Release output and any resume intent.
    Stop,
    /// Disable temporarily.
    Suspend,
    /// Reenable a suspended path.
    Resume,
}

impl Action {
    /// Validate against the last confirmed state. Returns the target and
    /// whether a transaction is required.
    pub const fn plan(self, state: State) -> Result<(State, bool)> {
        use State::{Idle, Running, Stopped, Suspended, Unknown};
        match (self, state) {
            (Self::Start, Idle | Stopped) | (Self::Resume, Suspended) => Ok((Running, true)),
            (Self::Stop, Running | Unknown) => Ok((Stopped, true)),
            (Self::Stop, Idle | Stopped | Suspended) => Ok((Stopped, false)),
            (Self::Suspend, Running) => Ok((Suspended, true)),
            _ => Err(Error::Invalid(Invalid::State)),
        }
    }
}
#[derive(Debug, Clone, Copy)]
struct Transition {
    from: State,
    to: State,
}
/// Trace owner for a single remote ETM service instance.
pub struct Controller {
    key: Service,
    server: Option<Server>,
    state: State,
    bound: Bound,
    pending: Option<Transition>,
    chan: Channel<[u8; coresight::REQUEST], [u8; coresight::REPLY]>,
}
impl Controller {
    /// Prepare discovery without sending requests.
    pub fn new(instance: u32, bound: Bound) -> Result<Self> {
        if bound.poll.as_nanos() == 0 || bound.limit.as_nanos() == 0 {
            return Err(Invalid::Bound.into());
        }
        Ok(Self {
            key: service(instance)?,
            server: None,
            state: State::Detached,
            bound,
            pending: None,
            chan: Channel::new([0; coresight::REQUEST], [0; coresight::REPLY]).map_err(channel)?,
        })
    }
    /// Current session state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Exact name service lookup key.
    pub const fn service(&self) -> Service {
        self.key
    }
    /// Current bound endpoint.
    pub const fn server(&self) -> Option<Server> {
        self.server
    }
    /// QMI publication and reply progress.
    pub const fn phase(&self) -> Phase {
        self.chan.state()
    }
    /// Accept a matching server announcement. Ignore an identical repeat.
    pub fn bind(&mut self, h: &(impl Diag + ?Sized), server: Server) -> Result<()> {
        if server.service != self.key
            || !server.address.is_data()
            || self.server.is_some_and(|s| s != server)
        {
            return Err(Invalid::Server.into());
        }
        self.server = Some(server);
        if self.state == State::Detached {
            enter(h, &mut self.state, State::Idle);
        }
        Ok(())
    }
    /// Retire a deleted server after discarding the endpoint. Ignore
    /// announcements for stale endpoints. Loss is not a confirmed stop.
    pub fn disconnect(&mut self, h: &(impl Diag + ?Sized), server: Server) -> bool {
        if self.server != Some(server) {
            return false;
        }
        let prior = self.pending.map_or(self.state, |p| p.from);
        // A generation change can fail the channel while the request
        // is still queued. Use the recorded publication phase.
        self.chan.disconnect(h);
        let uncertain = matches!(prior, State::Running | State::Unknown)
            || self
                .chan
                .interruption()
                .is_some_and(ipc::qmi::Interrupted::may_have_run);
        self.retire(
            h,
            if uncertain {
                State::Unknown
            } else {
                State::Detached
            },
        );
        true
    }
    /// Call only after remote processor reset has stopped trace and the
    /// old endpoint, including outstanding replies, has been discarded.
    pub fn reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.retire(h, State::Detached);
    }
    fn retire(&mut self, h: &(impl Diag + ?Sized), next: State) {
        self.server = None;
        self.pending = None;
        self.chan.reset(h);
        enter(h, &mut self.state, next);
    }
    /// Queue one state change. False means no remote transaction is needed.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), action: Action) -> Result<bool> {
        if self.server.is_none() {
            return Err(Invalid::Server.into());
        }
        let (to, send) = action.plan(self.state)?;
        if !send {
            enter(h, &mut self.state, to);
            return Ok(false);
        }
        let req = SetEtm(to == State::Running);
        self.chan
            .begin(h, |dst, id| req.write(dst, id))
            .map_err(channel)?;
        self.pending = Some(Transition {
            from: self.state,
            to,
        });
        enter(h, &mut self.state, State::Changing);
        Ok(true)
    }
    /// Retract only an unpublished request. Once sent, finish that
    /// transaction or retire the failed transport.
    pub fn cancel_unsent(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.phase() != Phase::Queued {
            return Err(Invalid::State.into());
        }
        let pending = self.pending.ok_or(Invalid::State)?;
        self.chan.cancel_unsent(h).map_err(channel)?;
        self.pending = None;
        enter(h, &mut self.state, pending.from);
        Ok(())
    }
    fn commit(&mut self, h: &(impl Diag + ?Sized), reply: Result<()>) -> Result<()> {
        let transition = self.pending.take().ok_or(Invalid::State)?;
        let next = match reply {
            Ok(()) => transition.to,
            Err(Error::Device(Fault::Rejected(_))) => transition.from,
            Err(_) => State::Unknown,
        };
        enter(h, &mut self.state, next);
        reply
    }
    /// Progress at most one transport step. Returns true after confirmation.
    pub fn poll(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<bool> {
        if self.pending.is_none() {
            return Err(Invalid::State.into());
        }
        let step = self.chan.step(p, h, &mut |_| {}).map_err(channel)?;
        if step != Step::Reply {
            return Ok(false);
        }
        let reply = status(self.chan.complete(h).map_err(channel)?);
        self.commit(h, reply)?;
        Ok(true)
    }
    /// Resume waiting with a fresh timeout. Never republish a sent request.
    pub async fn finish(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + Sleep + ?Sized),
    ) -> Result<()> {
        if self.pending.is_none() {
            return Err(Invalid::State.into());
        }
        let reply = status(
            self.chan
                .finish(p, h, self.bound, &mut |_| {})
                .await
                .map_err(channel)?,
        );
        self.commit(h, reply)
    }
    /// Submit and await one operation. linux: remote_etm_enable, remote_etm_disable.
    pub async fn execute(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        action: Action,
    ) -> Result<()> {
        if self.begin(h, action)? {
            self.finish(p, h).await?;
        }
        Ok(())
    }
}
fn status(msg: Message<'_>) -> Result<()> {
    let s = coresight::status(msg).map_err(Fault::Reply)?;
    if s.is_ok() {
        Ok(())
    } else {
        Err(Fault::Rejected(s).into())
    }
}
