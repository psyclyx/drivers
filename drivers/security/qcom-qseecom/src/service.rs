//! QSEE version discovery and trusted kernel listener service.
use crate::{
    Controller, Error, Event, Fault, ListenerMode, Result, Server, State,
    ctrl::Action,
    error::{LISTENER, POLICY, STATE, message},
    monitor, workspace,
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, lifecycle::enter};
use qtee::app::{FEATURE_ALLOWLIST, Features, Listener, feature};
use scm::{Reply, Scm, service};

impl<D: DmaBuffer> Controller<'_, '_, D> {
    pub(super) fn probe(
        &mut self,
        h: &(impl Diag + ?Sized),
        action: Action,
        r: Reply,
    ) -> Result<()> {
        let v = feature(r.0[0]).map_err(message)?;
        let (features, sessions) = match action {
            Action::Version => {
                self.submit(
                    h,
                    Action::Allowlist(v),
                    service::feature(u64::from(FEATURE_ALLOWLIST)),
                );
                return Ok(());
            }
            Action::Allowlist(os) => {
                let features = Features { os, allowlist: v };
                self.cfg
                    .compatible(features, self.apps, workspace::region(&self.workspace.mem))?;
                if self.cfg.listeners == ListenerMode::Detect && !self.servers.is_empty() {
                    self.submit(
                        h,
                        Action::Discover(features),
                        service::available(monitor::REGISTER_SESSION),
                    );
                    return Ok(());
                }
                (features, self.cfg.listeners == ListenerMode::Session)
            }
            Action::Discover(features) => {
                if v > 1 {
                    return Err(message(qtee::Error::Result));
                }
                (features, v == 1)
            }
            _ => return Err(STATE),
        };
        self.features = Some(features);
        self.sessions = sessions;
        self.done(h, Event::Ready(features));
        Ok(())
    }
    fn index(&self, id: u32, active: bool) -> Result<u16> {
        let i = self.servers.iter().position(|s| s.id == id).ok_or(POLICY)?;
        if self.servers[i].registered != active {
            return Err(STATE);
        }
        Ok(i as u16)
    }
    fn active(&self, id: u32) -> Option<Server> {
        self.server(id).copied().filter(Server::registered)
    }
    /// Publish and register one approved listener's dedicated buffer.
    pub async fn register(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        id: u32,
    ) -> Result<Event> {
        self.running()?;
        let i = self.index(id, false)?;
        let r = self
            .workspace
            .register(h, self.servers[usize::from(i)], self.sessions);
        self.submit(h, Action::Register(i, true), r);
        self.drive(s, h).await
    }
    /// Remove a listener registration. The buffer remains pinned through
    /// the final successful acknowledgement.
    pub async fn deregister(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        id: u32,
    ) -> Result<Event> {
        self.running()?;
        let i = self.index(id, true)?;
        self.submit(h, Action::Register(i, false), monitor::deregister(id));
        self.drive(s, h).await
    }
    fn context(&self, action: Action, listener: Listener) -> Result<u32> {
        if self.sessions {
            return Ok(listener.context);
        }
        let (Action::Send(handle, ..) | Action::Close(handle)) = action else {
            return Err(LISTENER);
        };
        Ok(self.application(handle)?.id)
    }
    pub(super) fn handoff(&mut self, h: &(impl Diag + ?Sized), listener: Listener) -> Result<()> {
        if self.rounds >= self.cfg.rounds {
            return Err(Error::Device(Fault::Rounds));
        }
        if listener.id == 0 {
            return Err(LISTENER);
        }
        let target = self.active(listener.id);
        let (event, state) = if listener.blocked {
            if target.is_none() {
                return Err(LISTENER);
            }
            self.context(self.action.ok_or(STATE)?, listener)?;
            (Event::Blocked(listener), State::Blocked)
        } else {
            if let Some(svc) = target {
                self.workspace
                    .mem
                    .sync_for_cpu(svc.offset as usize, svc.bytes as usize);
            }
            (Event::Listener(listener), State::Listener)
        };
        self.rounds += 1;
        self.event = Some(event);
        enter(h, &mut self.state, state);
        Ok(())
    }
    /// Admit a listener handoff from a suspended SMCINVOKE call. Pass
    /// only the actual event from the same secure monitor, and keep that
    /// client pinned until it receives [`Event::Object`].
    pub fn from_object(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        listener: Listener,
    ) -> Result<Event> {
        self.running()?;
        h.fence(Fence::DmaRead);
        self.action = Some(Action::Object);
        self.event = None;
        if let Err(e) = self.handoff(h, listener) {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.event.ok_or(STATE)
    }
    /// Read the registered listener buffer. Its private protocol determines
    /// the meaningful prefix. Unknown listeners can only be rejected.
    pub fn listener(&self, dst: &mut [u8]) -> Result<usize> {
        let Some(Event::Listener(l)) = self.event else {
            return Err(STATE);
        };
        let svc = self.active(l.id).ok_or(POLICY)?;
        self.workspace.read(svc.offset, svc.bytes, dst)
    }
    /// Respond once to a listener. Pass `None` to reject. Only a
    /// registered service may return data, and unused bytes are scrubbed.
    pub async fn answer(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        bytes: Option<&[u8]>,
    ) -> Result<Event> {
        let Some(Event::Listener(l)) = self.event else {
            return Err(STATE);
        };
        let action = self.action.ok_or(STATE)?;
        let r = self
            .workspace
            .answer(h, l.id, self.active(l.id), bytes, self.tables()?)?;
        self.submit(h, action, r);
        self.drive(s, h).await
    }
    /// Continue a blocked request after its previous listener owner
    /// releases the service. The completion may request another handoff.
    pub async fn resume(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<Event> {
        let Some(Event::Blocked(listener)) = self.event else {
            return Err(STATE);
        };
        let action = self.action.ok_or(STATE)?;
        let context = self.context(action, listener)?;
        self.submit(h, action, monitor::resume(self.sessions, context));
        self.drive(s, h).await
    }
}
