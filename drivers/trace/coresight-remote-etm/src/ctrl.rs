//! Connection tracking and one recoverable SET_ETM transaction.
use crate::{Error, Fault, Invalid, Result, error::channel};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms};
use ipc::{
    Packet,
    qmi::{Channel, State as Phase, Step},
};
use qmi::{
    Message,
    coresight::{self, AssignEtr, AssignIds, SetEtm},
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
    message: u16,
}
/// Trace owner for a single remote ETM service instance.
pub struct Controller {
    key: Service,
    server: Option<Server>,
    state: State,
    bound: Bound,
    pending: Option<Transition>,
    chan: Channel<[u8; coresight::MAX_REQUEST], [u8; coresight::REPLY]>,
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
            chan: Channel::new([0; coresight::MAX_REQUEST], [0; coresight::REPLY])
                .map_err(channel)?,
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
        self.sent(h, to, coresight::SET_ETM);
        Ok(true)
    }
    fn sent(&mut self, h: &(impl Diag + ?Sized), to: State, message: u16) {
        self.pending = Some(Transition {
            from: self.state,
            to,
            message,
        });
        enter(h, &mut self.state, State::Changing);
    }
    fn quiet(&self) -> Result<()> {
        if self.server.is_none() {
            return Err(Invalid::Server.into());
        }
        match self.state {
            State::Idle | State::Stopped | State::Suspended => Ok(()),
            _ => Err(Invalid::State.into()),
        }
    }
    /// Queue the hand over of a trace router while the output is off. The
    /// new owner must have access to the buffer first and keep it until the
    /// router was handed back. After an uncertain reply only a confirmed
    /// stop allows another attempt. linux: coresight_qmi_etr_assign.
    pub fn begin_router(&mut self, h: &(impl Diag + ?Sized), etr: AssignEtr) -> Result<()> {
        self.quiet()?;
        self.chan
            .begin(h, |dst, id| etr.write(dst, id))
            .map_err(channel)?;
        self.sent(h, self.state, coresight::ASSIGN_ETR);
        Ok(())
    }
    /// Queue the trace IDs of a source while the output is off.
    /// linux: coresight_qmi_assign_atid.
    pub fn begin_ids(&mut self, h: &(impl Diag + ?Sized), ids: AssignIds<'_>) -> Result<()> {
        self.quiet()?;
        self.chan
            .begin(h, |dst, id| ids.write(dst, id))
            .map_err(channel)?;
        self.sent(h, self.state, coresight::ASSIGN_IDS);
        Ok(())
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
        let id = self.pending.ok_or(Invalid::State)?.message;
        let step = self.chan.step(p, h, &mut |_| {}).map_err(channel)?;
        if step != Step::Reply {
            return Ok(false);
        }
        let reply = status(self.chan.complete(h).map_err(channel)?, id);
        self.commit(h, reply)?;
        Ok(true)
    }
    /// Resume waiting with a fresh timeout. Never republish a sent request.
    pub async fn finish(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + Sleep + ?Sized),
    ) -> Result<()> {
        let id = self.pending.ok_or(Invalid::State)?.message;
        let reply = status(
            self.chan
                .finish(p, h, self.bound, &mut |_| {})
                .await
                .map_err(channel)?,
            id,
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
    /// Hand a trace router over and await the reply.
    pub async fn assign_router(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        etr: AssignEtr,
    ) -> Result<()> {
        self.begin_router(h, etr)?;
        self.finish(p, h).await
    }
    /// Set the trace IDs of a source and await the reply.
    pub async fn assign_ids(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        ids: AssignIds<'_>,
    ) -> Result<()> {
        self.begin_ids(h, ids)?;
        self.finish(p, h).await
    }
}
fn status(msg: Message<'_>, id: u16) -> Result<()> {
    let s = coresight::status_of(msg, id).map_err(Fault::Reply)?;
    if s.is_ok() {
        Ok(())
    } else {
        Err(Fault::Rejected(s).into())
    }
}
