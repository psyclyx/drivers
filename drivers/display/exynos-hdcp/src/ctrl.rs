//! Authentication and connection lifecycle.
//! linux: auth-control.c hdcp_worker, hdcp_dplink_connect_state,
//! hdcp_dplink_handle_irq and auth-state.c.
use crate::{
    Config, Error, Fault, Invalid, Policy, Result, Scratch, Unsupported, Wait,
    channel::Channel,
    sink,
    wire::{self, Command},
};
use dp::hdcp::{Capabilities, Status, Topology, Version, modern};
use dp_aux::Aux;
use gsa::Phase;
use hw::{Diag, Instant, Sleep, lifecycle::enter, wait};
use ipc::Packet;

/// Owner-visible state. Only [`Self::Protected`] can expose a session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No link notification sent yet.
    New,
    /// Informing the service and verifying that encryption is off.
    Connecting,
    /// Connected with no protected content.
    Idle,
    /// Trusted demand or authentication in progress.
    Authenticating,
    /// Verification and encryption readback complete.
    Protected,
    /// Withhold protected content until checks complete.
    Checking,
    /// Draining the service and withdrawing protection.
    Stopping,
    /// Cleanly disconnected.
    Detached,
    /// Disconnect, or rebind and reconcile.
    Failed,
}
hw::staged! {State{
    New=>Attached, Connecting=>Handoff, Idle=>Configured,
    Authenticating=>Configured, Protected=>Running, Checking=>Configured,
    Stopping=>Configured, Detached=>Stopped, Failed=>Failed,
}}
/// Last verified link state. Only current while the same session is
/// advertised by [`Controller::session`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Session {
    /// Negotiated wire protocol.
    pub version: Version,
    /// Repeater topology, if any.
    pub topology: Option<Topology>,
}
/// Outcome of a receiver status check.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Authentication and protection are still valid.
    Unchanged,
    /// A fresh receiver list and stream response were verified.
    Topology,
    /// Encryption was withdrawn. A fresh handshake is required.
    Revoked {
        /// Receiver status that triggered the action.
        status: Status,
        /// The remaining attempt budget permits another handshake.
        retry: bool,
    },
}
#[derive(Clone, Copy)]
enum Stop {
    Drain,
    Disable,
    Confirm,
    Notify,
}

/// One trained SST link and its dedicated, connected Trusty endpoint.
pub struct Controller<'a, P> {
    pub(crate) channel: Channel<'a, P>,
    pub(crate) cfg: Config,
    state: State,
    since: Instant,
    attempts: u8,
    session: Option<Session>,
    may_encrypt: bool,
    stop: Stop,
}
impl<'a, P: Packet> Controller<'a, P> {
    /// Attach an exclusively held Trusty endpoint. It must have no
    /// unread replies.
    pub fn new(port: P, scratch: &'a mut Scratch, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            channel: Channel::new(port, scratch, cfg.timeouts.packet)?,
            cfg,
            state: State::New,
            since: Instant::ZERO,
            attempts: 0,
            session: None,
            may_encrypt: false,
            stop: Stop::Drain,
        })
    }
    /// Reconcile a lost connection. Quiesce the old endpoint and any
    /// outstanding service operation first. Call [`Self::disconnect`]
    /// on this replacement channel before establishing a new session.
    /// Preserve [`Self::attempts`] across a logical reconnection.
    pub fn recover(
        h: &(impl Diag + ?Sized),
        port: P,
        scratch: &'a mut Scratch,
        cfg: Config,
        attempts: u8,
    ) -> Result<Self> {
        let mut c = Self::new(port, scratch, cfg)?;
        c.may_encrypt = true;
        c.attempts = attempts;
        enter(h, &mut c.state, State::Failed);
        Ok(c)
    }
    /// Return the endpoint. If teardown failed, the caller must isolate
    /// the display and close this connection before recovery.
    pub fn into_port(self) -> P {
        self.channel.release()
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Count retained across logical disconnects.
    pub const fn attempts(&self) -> u8 {
        self.attempts
    }
    /// Active service exchange state.
    pub const fn phase(&self) -> Phase {
        self.channel.exchange.phase()
    }
    /// Outstanding command, without its payload.
    pub const fn pending(&self) -> Option<Command> {
        self.channel.exchange.pending()
    }
    /// Verified encryption and authentication. Never present during
    /// setup, cancellation, failure, revocation or topology validation.
    pub const fn session(&self) -> Option<Session> {
        self.session
    }
    /// Mark physical removal after a successful disconnect.
    pub fn unplug(&mut self) -> Result<()> {
        if self.state != State::Detached {
            return Err(Invalid::State.into());
        }
        self.attempts = 0;
        Ok(())
    }
    fn publish(&mut self, h: &(impl Diag + ?Sized), s: Session) {
        self.channel.scratch.clear();
        self.session = Some(s);
        enter(h, &mut self.state, State::Protected);
    }
    async fn readback(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        v: Option<Version>,
    ) -> Result<()> {
        let wanted = wire::level(v);
        let got = self.channel.call(h, Command::Get).await?;
        if got != wanted {
            return Err(Fault::Cipher { wanted, got }.into());
        }
        self.may_encrypt = v.is_some();
        Ok(())
    }
    async fn disable(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.channel.call(h, Command::Set(None)).await?;
        self.readback(h, None).await
    }
    async fn fail(&mut self, h: &(impl Sleep + Diag + ?Sized), error: Error) -> Error {
        enter(h, &mut self.state, State::Failed);
        if self.may_encrypt && self.phase() == Phase::Ready {
            // linux: auth-state.c hdcp_tee_disable_enc. Preserve the
            // primary failure. A failed disable still requires teardown.
            hw::ignore(h, Wait::Release, self.disable(h).await);
        }
        error
    }
    /// Notify a trained link. The caller must keep protected output
    /// blank until [`Self::authenticate`] succeeds.
    pub async fn connect(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::New | State::Detached) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Connecting);
        // Firmware can retain encryption from a previous owner. Even
        // cancellation during the first send must leave disconnect
        // responsible for revocation and readback.
        self.may_encrypt = true;
        if let Err(e) = self.channel.call(h, Command::Connect(true)).await {
            return Err(self.fail(h, e).await);
        }
        self.since = h.now();
        if let Err(e) = self.readback(h, None).await {
            return Err(self.fail(h, e).await);
        }
        enter(h, &mut self.state, State::Idle);
        Ok(())
    }
    /// Authenticate if either firmware or the host requests protection.
    /// A false `desired` still honors a trusted demand. A caller cannot
    /// lower the trusted requirement. An authentication failure never
    /// triggers a downgrade. Call [`Self::disconnect`] after cancellation.
    pub async fn authenticate(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
        desired: bool,
    ) -> Result<Option<Session>> {
        if self.state != State::Idle {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Authenticating);
        match self.run(h, a, desired).await {
            Ok(Some(s)) => self.publish(h, s),
            Ok(None) => enter(h, &mut self.state, State::Idle),
            Err(e) => return Err(self.fail(h, e).await),
        }
        Ok(self.session)
    }
    async fn run(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
        desired: bool,
    ) -> Result<Option<Session>> {
        let demand = self.channel.call(h, Command::Demand).await?;
        if !desired && demand == 0 {
            return Ok(None);
        }
        let policy = self.cfg.policy.effective(demand)?;
        if self.attempts >= self.cfg.retries.connection {
            return Err(Fault::Attempts.into());
        }
        self.attempts += 1;
        wait::delay(
            h,
            self.cfg
                .timeouts
                .settle
                .saturating_sub(h.now().since(self.since)),
        )
        .await;
        let s = self.negotiate(h, a, policy).await?;
        if s.version == Version::V22 {
            wait::delay(h, self.cfg.timeouts.encryption).await;
        }
        self.require(h, s.version).await?;
        self.may_encrypt = true;
        self.channel.call(h, Command::Set(Some(s.version))).await?;
        self.readback(h, Some(s.version)).await?;
        Ok(Some(s))
    }
    async fn require(&mut self, h: &(impl Sleep + Diag + ?Sized), version: Version) -> Result<()> {
        let demand = self.channel.call(h, Command::Demand).await?;
        if !self.cfg.policy.effective(demand)?.permits(version) {
            return Err(Unsupported::Version.into());
        }
        Ok(())
    }
    async fn negotiate(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
        policy: Policy,
    ) -> Result<Session> {
        if policy != Policy::LegacyOnly {
            let mut caps = [0; 3];
            sink::read(a, h, modern::RX_CAPS, &mut caps).await?;
            if Capabilities::modern(caps).capable {
                return self.modern(h, a, caps).await;
            }
            // A receiver claiming modern support at an unknown version
            // cannot safely be treated as a legacy-only receiver.
            if caps[2] & 2 != 0 {
                return Err(Unsupported::Version.into());
            }
        }
        if policy == Policy::Require22 {
            return Err(Unsupported::Version.into());
        }
        self.legacy(h, a).await
    }
    /// Revalidate a protected session after a DisplayPort CP_IRQ, a
    /// firmware demand change or a periodic link check. Quiesce protected
    /// scanout before the call. On a failure or cancellation disconnect.
    pub async fn check(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<Action> {
        let mut session = self.session.take().ok_or(Invalid::State)?;
        enter(h, &mut self.state, State::Checking);
        match self.inspect(h, a, &mut session).await {
            Ok(action @ Action::Revoked { .. }) => {
                enter(h, &mut self.state, State::Idle);
                Ok(action)
            }
            Ok(action) => {
                self.publish(h, session);
                Ok(action)
            }
            Err(e) => Err(self.fail(h, e).await),
        }
    }
    async fn inspect(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
        session: &mut Session,
    ) -> Result<Action> {
        let status = sink::status(a, h, session.version).await?;
        if status.failed() || status.reauthenticate() {
            self.disable(h).await?;
            return Ok(Action::Revoked {
                status,
                retry: self.attempts < self.cfg.retries.connection,
            });
        }
        let mut action = Action::Unchanged;
        if status.ready() && session.version == Version::V22 {
            if session.topology.is_none() {
                return Err(Fault::Sink(status).into());
            }
            session.topology = Some(self.repeater(h, a).await?);
            action = Action::Topology;
        }
        self.require(h, session.version).await?;
        self.readback(h, Some(session.version)).await?;
        Ok(action)
    }
    /// Drain a cancelled operation, revoke encryption with readback
    /// and notify disconnection. Resume this operation on timeout or
    /// cancellation. A poisoned service connection requires recovery.
    pub async fn disconnect(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if matches!(self.state, State::New | State::Detached) {
            enter(h, &mut self.state, State::Detached);
            return Ok(());
        }
        self.session = None;
        enter(h, &mut self.state, State::Stopping);
        loop {
            self.stop = match self.stop {
                Stop::Drain => {
                    self.channel.drain(h).await?;
                    if self.may_encrypt {
                        Stop::Disable
                    } else {
                        Stop::Notify
                    }
                }
                Stop::Disable => {
                    self.channel.call(h, Command::Set(None)).await?;
                    Stop::Confirm
                }
                Stop::Confirm => {
                    if let Err(e) = self.readback(h, None).await {
                        if self.phase() == Phase::Ready {
                            self.stop = Stop::Disable;
                        }
                        return Err(e);
                    }
                    Stop::Notify
                }
                Stop::Notify => {
                    self.channel.call(h, Command::Connect(false)).await?;
                    self.channel.scratch.clear();
                    enter(h, &mut self.state, State::Detached);
                    self.stop = Stop::Drain;
                    return Ok(());
                }
            };
        }
    }
}
