//! One QSH client on an ordered, peer-bound packet edge.
mod session;
use crate::{
    Command, Effect, Error, Event, Fault, Protocol, Request, Result, Suid, Version, Wait,
    error::{BUSY, LENGTH, STATE, STORAGE, STREAM, transport},
    wire::{self, Incoming, Link},
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms, wait::Paced};
use ipc::Packet;
use session::{Drain, Session};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Buffers validated, transport externally owned.
    Attached,
    /// Accepting requests and asynchronous events.
    Running,
    /// Waiting for packet capacity.
    Sending,
    /// One published operation awaiting a response.
    Waiting,
    /// Session closed.
    Stopped,
    /// Lost connection or malformed service traffic.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Sending => Running,
        Waiting => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Bounded service operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Connection or disconnect publication.
    pub connect: Bound,
    /// Per-command acknowledgement.
    pub response: Bound,
    /// Flush completion indication.
    pub flush: Bound,
}

impl Timeouts {
    /// QSH direct-session connect limit and AOSP see_helper.h response
    /// and indication limits. Poll intervals are configurable host policy.
    pub const LINUX: Self = Self {
        connect: Bound::new(ms(500), ms(5)),
        response: Bound::new(ms(1000), ms(1)),
        flush: Bound::new(ms(2000), ms(1)),
    };
}
/// Client transport and wait policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Port framing.
    pub protocol: Protocol,
    /// Wait limits.
    pub timeouts: Timeouts,
}

impl Config {
    /// QSH QMI default, requesting jumbo reports.
    pub const LINUX: Self = Self {
        protocol: Protocol::Qmi { jumbo: true },
        timeouts: Timeouts::LINUX,
    };
}
/// Accepted or pending sensor operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket {
    /// Target sensor.
    pub suid: Suid,
    /// Sensor-specific request number.
    pub id: u32,
    /// State change on acceptance.
    pub effect: Effect,
    /// QMI transaction, absent on direct channels.
    pub transaction: Option<u16>,
}

/// Pending operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// Direct channel handshake.
    Connect,
    /// One sensor command.
    Request(Ticket),
    /// Version request with optional QMI transaction.
    Version(Option<u16>),
    /// Direct channel release.
    Disconnect,
}

impl Operation {
    fn bound(self, timeouts: Timeouts) -> (Wait, Bound) {
        match self {
            Self::Connect => (Wait::Connect, timeouts.connect),
            Self::Disconnect => (Wait::Disconnect, timeouts.connect),
            _ => (Wait::Exchange, timeouts.response),
        }
    }
}
/// One completed operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Direct channel open.
    Connected(Link),
    /// Sensor request accepted.
    Accepted(Ticket),
    /// Version fields.
    Version(Version),
    /// Direct channel release published.
    Disconnected,
}

/// One bounded port operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// Nothing available.
    Idle,
    /// Outgoing request pending packet space.
    Blocked,
    /// Request published.
    Sent,
    /// Indication or unrelated traffic delivered.
    Received,
    /// Request finished.
    Complete(Outcome),
}

/// Borrowed inbound traffic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Notice<'a> {
    /// An event for this session, possibly before the command response.
    Event(Event<'a>),
    /// Different connection handle or client ID.
    Foreign(Incoming<'a>),
    /// Reply without a corresponding pending operation.
    Unmatched(Incoming<'a>),
}

/// Storage for one active stream. Multiple directory registrations share
/// the lookup SUID slot. A reconfiguration reuses the existing slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slot {
    suid: Option<Suid>,
    id: u32,
    drain: Drain,
}
impl Slot {
    /// Vacant slot.
    pub const EMPTY: Self = Self {
        suid: None,
        id: 0,
        drain: Drain::Idle,
    };
    /// SUID of this active stream, if any.
    pub const fn suid(self) -> Option<Suid> {
        self.suid
    }
    /// Most recently accepted subscription command.
    pub const fn command(self) -> Option<u32> {
        if self.suid.is_some() {
            Some(self.id)
        } else {
            None
        }
    }
    /// Whether the firmware owes a flush event.
    pub const fn flushing(self) -> bool {
        matches!(self.drain, Drain::Pending)
    }
}
/// Session storage, retained until controller drop.
#[derive(Debug)]
pub struct Buffers<'a> {
    /// Largest outgoing service packet.
    pub request: &'a mut [u8],
    /// Largest incoming service packet including all headers.
    pub packet: &'a mut [u8],
    /// One slot per concurrently subscribed SUID.
    pub subscriptions: &'a mut [Slot],
}

/// One QMI client or one ordered direct-channel handle.
#[must_use]
pub struct Controller<'a> {
    config: Config,
    boot: ipc::Binding,
    session: Session<'a>,
    tx: &'a mut [u8],
    rx: &'a mut [u8],
    used: usize,
    transactions: qmi::Transactions,
}
impl<'a> Controller<'a> {
    /// Attach storage without touching the port. Match receive storage to the
    /// service MTU. Small buffers support a correspondingly limited profile.
    pub fn new(buffers: Buffers<'a>, config: Config) -> Result<Self> {
        let Buffers {
            request: tx,
            packet: rx,
            subscriptions,
        } = buffers;
        if tx.is_empty() || rx.is_empty() {
            return Err(STORAGE);
        }
        Ok(Self {
            config,
            boot: ipc::Binding::new(),
            session: Session::new(subscriptions),
            tx,
            rx,
            used: 0,
            transactions: qmi::Transactions::new(),
        })
    }
    /// Current stage of the session.
    pub const fn state(&self) -> State {
        self.session.state
    }
    /// Pending operation, retained across interrupted waits.
    pub const fn pending(&self) -> Option<Operation> {
        self.session.pending
    }
    /// Interrupted command identity, retained until [Self::after_reset].
    /// Loss while publishing can leave the remote effect unknown.
    pub const fn interrupted(&self) -> Option<Operation> {
        self.session.interrupted
    }
    /// First sensor-discovery completion timestamp in the current
    /// session. This service-wide marker survives a directory disable.
    pub const fn discovery_time(&self) -> Option<u64> {
        self.session.discovery
    }
    pub(crate) fn directory_generation(&self) -> Option<u64> {
        matches!(
            self.state(),
            State::Running | State::Sending | State::Waiting
        )
        .then_some(self.session.directory)
    }
    /// Direct-channel limits, once connected.
    pub const fn link(&self) -> Option<Link> {
        self.session.link
    }
    /// Remote client identifier if known.
    pub const fn client(&self) -> Option<u64> {
        self.session.client
    }
    /// Active stream state, independent of a pending reconfiguration.
    pub fn subscription(&self, suid: Suid) -> Option<Slot> {
        self.session.slot(suid)
    }
    /// All active streams.
    pub fn subscriptions(&self) -> impl Iterator<Item = Slot> + '_ {
        self.session
            .slots
            .iter()
            .copied()
            .filter(|s| s.suid.is_some())
    }
    /// Start a session. A QMI service has already been opened by the caller.
    /// Direct channels return an operation to drive with [`Self::finish`].
    pub fn begin_start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Operation>> {
        if !matches!(self.state(), State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.boot.reset();
        let protocol = self.config.protocol;
        if protocol.direct() {
            self.used = protocol.connection(self.tx, None)?;
            self.session.stage(h, Operation::Connect);
            Ok(Some(Operation::Connect))
        } else {
            enter(h, &mut self.session.state, State::Running);
            Ok(None)
        }
    }
    /// Begin orderly release once all subscriptions are disabled.
    pub fn begin_stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Operation>> {
        self.session.idle()?;
        if self.subscriptions().next().is_some() {
            return Err(BUSY);
        }
        if let Some(link) = self.link() {
            self.used = self
                .config
                .protocol
                .connection(self.tx, Some(link.handle))?;
            self.session.stage(h, Operation::Disconnect);
            Ok(Some(Operation::Disconnect))
        } else {
            self.session.stopped(h);
            Ok(None)
        }
    }
    fn transaction(&mut self, id: u16) -> Option<u16> {
        if self.config.protocol.direct() {
            None
        } else {
            Some(self.transactions.request(id).transaction)
        }
    }
    /// Prepare a version query.
    pub fn begin_version<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.session.idle()?;
        let t = self.transaction(wire::VERSION);
        self.used = self.config.protocol.version(self.tx, t.unwrap_or(0))?;
        self.session.stage(h, Operation::Version(t));
        Ok(())
    }
    /// Serialize one sensor request and reserve its local effect. No bytes are
    /// published until [`Self::advance`]. A blocked or rejected update preserves
    /// any previous subscription.
    pub fn begin<H: Diag + ?Sized>(&mut self, h: &H, request: Request<'_>) -> Result<Ticket> {
        self.session.idle()?;
        let ticket = Ticket {
            suid: request.suid,
            id: request.command.id(),
            effect: request.command.effect(),
            transaction: self.transaction(wire::COMMAND),
        };
        self.session.validate(ticket)?;
        let link = self.link();
        self.used = self.config.protocol.request(
            self.tx,
            ticket.transaction.unwrap_or(0),
            link.map_or(0, |l| l.handle),
            request,
        )?;
        if link
            .and_then(|l| l.request)
            .is_some_and(|n| self.used > n as usize)
        {
            return Err(LENGTH);
        }
        self.session.stage(h, Operation::Request(ticket));
        Ok(ticket)
    }
    /// Cancel only an unpublished operation. A published operation must be
    /// completed or discarded by recovering the port after a remote reset.
    pub fn cancel_unsent<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state() != State::Sending {
            return Err(STATE);
        }
        let next = if self.pending() == Some(Operation::Connect) {
            State::Attached
        } else {
            State::Running
        };
        self.session.pending = None;
        enter(h, &mut self.session.state, next);
        Ok(())
    }
    /// Revoke live IDs, subscriptions and flush state immediately on
    /// service withdrawal. Transport failure also performs this transition.
    /// Quiesce the previous peer before invoking [Self::after_reset].
    pub fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        self.session.lost(h);
    }
    /// Forget sessions and streams after the remote has stopped and all
    /// packets from the previous generation have been removed.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H) {
        self.boot.reset();
        self.session.slots.fill(Slot::EMPTY);
        self.session.stopped(h);
        self.used = 0;
    }
    /// Service at most one publication or one inbound packet. A blocked
    /// publication still permits dispatch to return receive credits.
    #[inline]
    pub fn advance<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notify: &mut impl FnMut(Notice<'_>),
    ) -> Result<Step> {
        let s = &mut self.session;
        if matches!(s.state, State::Sending | State::Waiting | State::Running)
            && !self.boot.bind(p.generation())
        {
            return Err(s.fail(h, Error::Gone));
        }
        match s.state {
            State::Sending => {
                if p.try_send(&self.tx[..self.used])
                    .map_err(|e| s.fail(h, transport(e)))?
                {
                    return s.published(h);
                }
            }
            State::Waiting | State::Running => {}
            _ => return Err(STATE),
        }
        let Some(n) = p.try_recv(self.rx).map_err(|e| s.fail(h, transport(e)))? else {
            return Ok(if s.state == State::Sending {
                Step::Blocked
            } else {
                Step::Idle
            });
        };
        let bytes = self
            .rx
            .get(..n)
            .ok_or_else(|| s.fail(h, Error::Device(Fault::Length(n))))?;
        let msg = self
            .config
            .protocol
            .parse(bytes)
            .map_err(|e| s.fail(h, e))?;
        if matches!(msg, Incoming::Report(_))
            && s.link
                .and_then(|l| l.indication)
                .is_some_and(|limit| n > limit as usize)
        {
            return Err(s.fail(h, Error::Device(Fault::Length(n))));
        }
        s.dispatch(h, msg, notify)
    }
    /// Resume any outstanding operation. A timeout leaves it pending.
    pub async fn finish<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notify: &mut impl FnMut(Notice<'_>),
    ) -> Result<Outcome> {
        let (label, bound) = self.pending().ok_or(STATE)?.bound(self.config.timeouts);
        let mut wait = Paced::start(h, label, bound);
        loop {
            if let Step::Complete(result) = self.advance(p, h, notify)? {
                return wait.ready(Ok(result));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Connect a client. Drive an interrupted direct connection with [`Self::finish`].
    pub async fn start<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notify: &mut impl FnMut(Notice<'_>),
    ) -> Result<()> {
        if self.begin_start(h)?.is_some() {
            self.finish(p, h, notify).await?;
        } else {
            self.boot.bind(p.generation());
        }
        Ok(())
    }
    /// Read firmware release information.
    pub async fn version<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notify: &mut impl FnMut(Notice<'_>),
    ) -> Result<Version> {
        self.begin_version(h)?;
        match self.finish(p, h, notify).await? {
            Outcome::Version(v) => Ok(v),
            _ => Err(STATE),
        }
    }
    /// Submit one sensor request. Completion is the acknowledgement, which
    /// can precede or follow asynchronous data.
    pub async fn execute<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        request: Request<'_>,
        notify: &mut impl FnMut(Notice<'_>),
    ) -> Result<Ticket> {
        self.begin(h, request)?;
        match self.finish(p, h, notify).await? {
            Outcome::Accepted(t) => Ok(t),
            _ => Err(STATE),
        }
    }
    /// Wait for delivery of a previously requested flush marker.
    pub async fn wait_flushed<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        suid: Suid,
        notify: &mut impl FnMut(Notice<'_>),
    ) -> Result<()> {
        self.session.idle()?;
        let mut wait = Paced::start(h, Wait::Flush, self.config.timeouts.flush);
        loop {
            match self.subscription(suid).ok_or(STREAM)?.drain {
                Drain::Idle => return wait.ready(Ok(())),
                Drain::Rejected(n) => return wait.ready(Err(Error::Device(Fault::Rejected(n)))),
                Drain::Pending => {}
            }
            self.advance(p, h, notify)?;
            if self.subscription(suid).is_some_and(Slot::flushing) {
                wait.not_yet_unread().await?;
            }
        }
    }
    /// Flush an active stream and wait for both acknowledgement and event.
    /// Serialize flush requests because the service can merge them.
    pub async fn flush<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        suid: Suid,
        notify: &mut impl FnMut(Notice<'_>),
    ) -> Result<()> {
        self.execute(p, h, Request::new(suid, Command::Flush), notify)
            .await?;
        self.wait_flushed(p, h, suid, notify).await
    }
    /// Disable streams in slot order and release the direct connection.
    /// Close the port externally after success. If interrupted, resume the
    /// current operation and re-enter shutdown for any remaining streams.
    pub async fn shutdown<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notify: &mut impl FnMut(Notice<'_>),
    ) -> Result<()> {
        if self.state() == State::Stopped {
            return Ok(());
        }
        self.session.idle()?;
        for i in 0..self.session.slots.len() {
            if let Some(suid) = self.session.slots[i].suid {
                self.execute(p, h, Request::new(suid, Command::Disable), notify)
                    .await?;
            }
        }
        if self.begin_stop(h)?.is_some() {
            self.finish(p, h, notify).await?;
        }
        Ok(())
    }
}
