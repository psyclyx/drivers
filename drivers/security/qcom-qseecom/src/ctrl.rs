//! Kernel client control plane and explicit listener continuation states.
use crate::{
    Application, Config, Error, Handle, Invalid, ListenerMode, Ownership, Result, Server,
    error::{self, IDENTITY, LISTENER, POLICY, STATE, message},
    monitor,
    workspace::{self, Workspace},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, lifecycle::enter};
use qtee::app::{Details, Features, Layout, Listener, Response};
use scm::{Reply, Request, Scm, qtee::Service, service::feature};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Attached to caller resources.
    Attached,
    /// Ready for the next operation.
    Running,
    /// Pending monitor submission following a verified busy rejection or continuation.
    Prepared,
    /// Call submitted, delivery uncertain.
    Pending,
    /// Listener request waiting for the kernel.
    Listener,
    /// Listener still in use by a different transaction.
    Blocked,
    /// All references and registrations released.
    Stopped,
    /// Invalid firmware state requiring trusted reset.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Prepared => Configured,
        Pending => Handoff,
        Listener => Handoff,
        Blocked => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Result returned to the serialized kernel worker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Service discovery succeeded.
    Ready(Features),
    /// Listener registration changed.
    Registered {
        /// Authorized listener number.
        id: u32,
        /// True after registration, false after deregistration.
        active: bool,
    },
    /// Requested application is not running. No image was configured.
    Absent,
    /// Application reference acquired.
    Opened(Handle),
    /// Application reply available. Read this many bytes via [`Controller::response`].
    Response(u32),
    /// Finish the listener request with [`Controller::answer`].
    Listener(Listener),
    /// Call [`Controller::resume`] once the listener is available.
    Blocked(Listener),
    /// Return these final registers to the suspended SMCINVOKE client.
    Object(Reply),
    /// Application reference released.
    Closed,
    /// Definitive firmware rejection. The operation has completed.
    Rejected {
        /// Signed service error.
        code: i32,
        /// Service-specific result data.
        details: Details,
    },
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Action {
    Version,
    Allowlist(u32),
    Discover(Features),
    Register(u16, bool),
    Lookup(u16),
    Authenticate(u16),
    Verify(u16, u32),
    Send(Handle, Layout, u32),
    Close(Handle),
    Object,
}
impl Action {
    pub(super) const fn probe(self) -> bool {
        matches!(self, Self::Version | Self::Allowlist(_) | Self::Discover(_))
    }
    pub(super) const fn continuation(self) -> bool {
        matches!(self, Self::Object | Self::Verify(..))
    }
}
/// A single approved kernel application set with one active call.
#[must_use]
pub struct Controller<'a, 'p, D> {
    pub(super) cfg: Config,
    pub(super) apps: &'a mut [Application<'p>],
    pub(super) servers: &'a mut [Server],
    pub(super) workspace: Workspace<D>,
    pub(super) features: Option<Features>,
    pub(super) sessions: bool,
    pub(super) state: State,
    pub(super) event: Option<Event>,
    pub(super) action: Option<Action>,
    pub(super) rounds: u16,
    request: Option<Request>,
    output: u32,
}
impl<'a, 'p, D: DmaBuffer> Controller<'a, 'p, D> {
    /// Validate the policy, command geometry and idle caller-owned tables.
    /// No DMA is read or published until [`Self::start`].
    pub fn new(
        mem: D,
        apps: &'a mut [Application<'p>],
        servers: &'a mut [Server],
        cfg: Config,
    ) -> Result<Self> {
        let capacity = cfg.validate(apps, servers, workspace::region(&mem))?;
        Ok(Self {
            cfg,
            apps,
            servers,
            workspace: Workspace { mem, capacity },
            features: None,
            sessions: false,
            state: State::Attached,
            event: None,
            action: None,
            request: None,
            rounds: 0,
            output: 0,
        })
    }
    /// Current control state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last completed operation or listener handoff.
    pub const fn event(&self) -> Option<Event> {
        self.event
    }
    /// Active integration policy.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Firmware features after successful discovery.
    pub const fn features(&self) -> Option<Features> {
        self.features
    }
    /// Selected listener ABI after discovery.
    pub fn listener_mode(&self) -> Option<ListenerMode> {
        self.features.map(|_| {
            if self.sessions {
                ListenerMode::Session
            } else {
                ListenerMode::Application
            }
        })
    }
    /// Bytes usable for application command pairs.
    pub const fn capacity(&self) -> u32 {
        self.workspace.capacity
    }
    /// Borrow a live application record.
    pub fn application(&self, h: Handle) -> Result<&Application<'p>> {
        Application::lookup(self.apps, h)
    }
    /// Inspect an authorized listener by its kernel service number.
    pub fn server(&self, id: u32) -> Option<&Server> {
        self.servers.iter().find(|s| s.id == id)
    }
    pub(super) fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    pub(super) fn tables(&self) -> Result<bool> {
        self.features.map(Features::tables).ok_or(STATE)
    }
    pub(super) fn submit(&mut self, h: &(impl Diag + ?Sized), action: Action, r: Request) {
        self.action = Some(action);
        self.request = Some(r);
        self.event = None;
        enter(h, &mut self.state, State::Prepared);
    }
    pub(super) fn done(&mut self, h: &(impl Diag + ?Sized), e: Event) -> Event {
        self.action = None;
        self.request = None;
        self.rounds = 0;
        self.event = Some(e);
        enter(h, &mut self.state, State::Running);
        e
    }
    /// Probe QSEE OS and grant-table versions, then select the listener ABI.
    pub async fn start(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<Event> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.workspace.clear(h);
        self.submit(
            h,
            Action::Version,
            feature(u64::from(qtee::FEATURE_QTEE_ID)),
        );
        self.drive(s, h).await
    }
    /// Acquire a reference by approved name. A missing application is
    /// authenticated only with the package fixed in [`Ownership`].
    pub async fn open(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        name: &[u8],
    ) -> Result<Event> {
        self.running()?;
        let i = self
            .apps
            .iter()
            .position(|a| a.profile.name == name)
            .ok_or(POLICY)?;
        if let Some(handle) = self.apps[i].reserve(i as u16)? {
            return Ok(self.done(h, Event::Opened(handle)));
        }
        let r = self.workspace.lookup(h, name);
        self.submit(h, Action::Lookup(i as u16), r);
        self.drive(s, h).await
    }
    /// Send one fixed-signature command. `payload` excludes the leading
    /// opcode and any alignment padding. Read [`Self::response`] before
    /// beginning another operation.
    pub async fn send(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        handle: Handle,
        opcode: u32,
        payload: &[u8],
    ) -> Result<Event> {
        self.running()?;
        let a = self.application(handle)?;
        let id = a.id;
        let method = a.method(opcode)?;
        let (r, layout) = self
            .workspace
            .send(h, id, method, payload, self.tables()?)?;
        self.submit(h, Action::Send(handle, layout, method.response), r);
        self.drive(s, h).await
    }
    /// Read the latest application response, excluding the wire padding.
    pub fn response(&self, dst: &mut [u8]) -> Result<usize> {
        let Some(Event::Response(n)) = self.event else {
            return Err(STATE);
        };
        self.workspace.read(self.output, n, dst)
    }
    /// Release one reference. A final managed close waits for confirmed
    /// shutdown. A rejection leaves the reference available.
    pub async fn close(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        handle: Handle,
    ) -> Result<Event> {
        self.running()?;
        let a = self.application(handle)?;
        if a.refs > 1 || !a.managed {
            let app = &mut self.apps[usize::from(handle.index)];
            app.refs -= 1;
            if app.refs == 0 {
                app.reset();
            }
            return Ok(self.done(h, Event::Closed));
        }
        let r = monitor::shutdown(a.id);
        self.submit(h, Action::Close(handle), r);
        self.drive(s, h).await
    }
    fn process(&mut self, h: &(impl Barrier + Diag + ?Sized), r: Reply) -> Result<()> {
        h.fence(Fence::DmaRead);
        self.request = None;
        let action = self.action.ok_or(STATE)?;
        if action.probe() {
            return self.probe(h, action, r);
        }
        let response = Response::parse(r.0).map_err(message)?;
        if let Response::Listener(listener) = response {
            return self.handoff(h, listener);
        }
        if action == Action::Object {
            self.done(h, Event::Object(r));
            return Ok(());
        }
        match response {
            Response::Success(d) => self.success(h, action, d),
            Response::Failure { code: -1, .. } if matches!(action, Action::Lookup(_)) => {
                let Action::Lookup(index) = action else {
                    return Err(STATE);
                };
                if let Ownership::Authenticate(img) =
                    self.apps[usize::from(index)].profile.ownership
                {
                    self.submit(h, Action::Authenticate(index), monitor::authenticate(img));
                } else {
                    self.done(h, Event::Absent);
                }
                Ok(())
            }
            Response::Failure { code, details } => {
                if matches!(action, Action::Verify(..)) {
                    return Err(IDENTITY);
                }
                self.done(h, Event::Rejected { code, details });
                Ok(())
            }
            _ => Err(LISTENER),
        }
    }
    fn success(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        action: Action,
        d: Details,
    ) -> Result<()> {
        let event = match action {
            Action::Register(index, active) => {
                let svc = &mut self.servers[usize::from(index)];
                svc.registered = active;
                if !active {
                    self.workspace.clear_listener(h, *svc);
                }
                Event::Registered { id: svc.id, active }
            }
            Action::Lookup(index) => {
                let id = d.application(false).map_err(message)?;
                Event::Opened(Application::opened(self.apps, index, id, false)?)
            }
            Action::Authenticate(index) => {
                let id = d.application(true).map_err(message)?;
                let r = self
                    .workspace
                    .lookup(h, self.apps[usize::from(index)].profile.name);
                self.submit(h, Action::Verify(index, id), r);
                return Ok(());
            }
            Action::Verify(index, id) => {
                if d.application(false).map_err(message)? != id {
                    return Err(IDENTITY);
                }
                Event::Opened(Application::opened(self.apps, index, id, true)?)
            }
            Action::Close(handle) => {
                self.apps[usize::from(handle.index)].reset();
                Event::Closed
            }
            Action::Send(_, layout, n) => {
                let response = layout.response();
                self.workspace
                    .mem
                    .sync_for_cpu(response.offset as usize, response.size as usize);
                self.output = response.offset;
                Event::Response(n)
            }
            _ => return Err(STATE),
        };
        self.done(h, event);
        Ok(())
    }
    fn receive(&mut self, h: &(impl Barrier + Diag + ?Sized), r: Reply) -> Result<Option<Event>> {
        if let Err(e) = self.process(h, r) {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        Ok(self.event)
    }
    /// Continue a verified pre-acceptance rejection or a prepared step.
    /// A transport error keeps [`State::Pending`] for reconciliation.
    pub async fn drive(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<Event> {
        if self.state != State::Prepared {
            return Err(STATE);
        }
        loop {
            let r = self.request.ok_or(STATE)?;
            enter(h, &mut self.state, State::Pending);
            let reply = match Service::Application
                .call(s, h, r, self.cfg.timeouts.busy)
                .await
            {
                Ok(r) => r,
                Err(e) => {
                    if matches!(e, scm::Error::Timeout { .. }) {
                        enter(h, &mut self.state, State::Prepared);
                    }
                    return Err(error::monitor(e));
                }
            };
            if let Some(e) = self.receive(h, reply)? {
                return Ok(e);
            }
        }
    }
    /// Reconcile a lost monitor reply. Only pass `None` if trusted
    /// transport evidence confirms non-delivery. If the returned event
    /// is absent, use [`Self::drive`] to resume the prepared request.
    pub fn resolve(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        reply: Option<Reply>,
    ) -> Result<Option<Event>> {
        if self.state != State::Pending {
            return Err(STATE);
        }
        if let Some(r) = reply {
            self.receive(h, r)
        } else {
            enter(h, &mut self.state, State::Prepared);
            Ok(None)
        }
    }
    /// Withdraw a rejected initial request. A suspended listener or
    /// accepted image always requires completion.
    pub fn cancel(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        let action = self.action.ok_or(STATE)?;
        if self.state != State::Prepared || action.continuation() || self.rounds != 0 {
            return Err(STATE);
        }
        self.action = None;
        self.request = None;
        self.workspace.clear_commands(h);
        enter(
            h,
            &mut self.state,
            if action.probe() {
                State::Attached
            } else {
                State::Running
            },
        );
        Ok(())
    }
    /// Stop after closing every application and deregistering listeners.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.running()?;
        if self.apps.iter().any(|a| a.refs != 0) || self.servers.iter().any(Server::registered) {
            return Err(Error::Invalid(Invalid::Active));
        }
        self.clean(h);
        Ok(())
    }
    fn clean(&mut self, h: &(impl Barrier + Diag + ?Sized)) {
        self.action = None;
        self.request = None;
        self.event = None;
        self.rounds = 0;
        self.features = None;
        self.sessions = false;
        self.workspace.clear(h);
        enter(h, &mut self.state, State::Stopped);
    }
    /// Forget all remote state after confirmed secure-domain reset and
    /// revocation of registrations. Never use this to abandon live DMA.
    pub fn after_reset(&mut self, h: &(impl Barrier + Diag + ?Sized)) {
        h.fence(Fence::Full);
        for app in &mut *self.apps {
            app.reset();
        }
        for svc in &mut *self.servers {
            svc.registered = false;
        }
        self.clean(h);
    }
    /// Recover the communication allocation after quiescence.
    pub fn into_buffers(self) -> D {
        self.workspace.mem
    }
}
