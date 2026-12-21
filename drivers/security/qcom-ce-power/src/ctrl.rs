//! Client ownership and ordered, resumable provider updates.
//!
//! linux: qcedev_ce_high_bw_req, qseecom_set_bandwidth,
//! __qseecom_add_bw_scale_down_timer and qseecom_bw_inactive_req_work.
use crate::{Config, Error, Fault, Invalid, Line, Result, Vote, plan::Step};
use hw::{Diag, Kind, Sleep, error::BusError, lifecycle::enter, time::Instant};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware requests.
    Stopped,
    /// All requested resources granted.
    Running,
    /// Release timer armed.
    Idle,
    /// More resources to change.
    Changing,
    /// A provider is active or the call was cancelled.
    Applying,
    /// Provider error requires recovery.
    Failed,
}
hw::staged! {
    State {
        Stopped => Stopped,
        Running => Running,
        Idle => Configured,
        Changing => Handoff,
        Applying => Handoff,
        Failed => Failed,
    }
}

/// A distinct engine user. Use separate clients for simultaneous work.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Client(u32);
impl Client {
    /// One of 32 caller-assigned slots.
    pub const fn new(slot: u8) -> Option<Self> {
        if slot < 32 {
            Some(Self(1u32 << slot))
        } else {
            None
        }
    }
    /// Slot number.
    pub const fn slot(self) -> u8 {
        self.0.trailing_zeros() as u8
    }
}
/// Direction after restoring a failed provider or cancelling between calls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// Finish the pending transaction.
    Apply,
    /// Reapply the previous logical state.
    Restore,
}
#[derive(Clone, Copy)]
struct Owners {
    clients: u32,
    deadline: Option<Instant>,
}
impl Owners {
    const STOPPED: Self = Self {
        clients: 0,
        deadline: None,
    };
    const fn on(self) -> bool {
        self.clients != 0 || self.deadline.is_some()
    }
    const fn state(self) -> State {
        if self.clients != 0 {
            State::Running
        } else if self.deadline.is_some() {
            State::Idle
        } else {
            State::Stopped
        }
    }
}
/// One host-engine or secure-engine clock and bandwidth consumer.
/// Use separate provider ports when they share physical resources.
#[must_use]
pub struct Controller<I> {
    cfg: Config<I>,
    state: State,
    committed: Owners,
    target: Owners,
    available: u8,
    granted: u8,
    uncertain: u8,
}
impl<I: Copy + Eq> Controller<I> {
    /// Check the configuration. Start with no requests on either provider.
    pub fn new(cfg: Config<I>) -> Result<Self> {
        Ok(Self {
            cfg,
            state: State::Stopped,
            committed: Owners::STOPPED,
            target: Owners::STOPPED,
            available: cfg.mask()?,
            granted: 0,
            uncertain: 0,
        })
    }
    /// Platform policy.
    pub const fn config(&self) -> Config<I> {
        self.cfg
    }
    /// Resource lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Committed logical client count.
    pub const fn users(&self) -> u32 {
        self.committed.clients.count_ones()
    }
    /// Whether the last completed transaction retains this client.
    pub const fn held(&self, c: Client) -> bool {
        self.committed.clients & c.0 != 0
    }
    /// True only after all requests for this client have succeeded.
    pub const fn ready(&self, c: Client) -> bool {
        matches!(self.state, State::Running) && self.held(c)
    }
    /// Time to request release after the last user. A new acquisition
    /// supersedes this timer.
    pub const fn deadline(&self) -> Option<Instant> {
        if matches!(self.state, State::Idle) {
            self.committed.deadline
        } else {
            None
        }
    }
    /// Current confirmed status of a supplied logical gate or path.
    /// Returns `None` while an operation is unresolved or for absent lines.
    pub const fn granted(&self, line: Line) -> Option<bool> {
        if self.available & line.bit() == 0 || self.uncertain & line.bit() != 0 {
            None
        } else {
            Some(self.granted & line.bit() != 0)
        }
    }
    fn settled(&self) -> Result<()> {
        match self.state {
            State::Stopped | State::Running | State::Idle => Ok(()),
            _ => Err(Error::Invalid(Invalid::Busy)),
        }
    }
    fn remaining(&self) -> u8 {
        let target = if self.target.on() { self.available } else { 0 };
        (target ^ self.granted) | self.uncertain
    }
    fn advance<H: Diag + ?Sized>(&mut self, h: &H) {
        let next = if self.remaining() == 0 {
            self.committed = self.target;
            self.committed.state()
        } else {
            State::Changing
        };
        if next != self.state {
            enter(h, &mut self.state, next);
        }
    }
    /// Start or join engine use and cancel any pending idle deadline.
    /// The same owner may renew a claim without nesting. Finish the
    /// [`Self::pending`] operations before using the engine.
    pub fn acquire<H: Diag + ?Sized>(&mut self, h: &H, c: Client) -> Result<()> {
        self.settled()?;
        self.target = Owners {
            clients: self.committed.clients | c.0,
            deadline: None,
        };
        self.advance(h);
        Ok(())
    }
    /// Relinquish the client after all its transfers and listeners end.
    /// On the last release start the timer or begin the shutdown sequence.
    pub fn release<H: Sleep + Diag + ?Sized>(&mut self, h: &H, c: Client) -> Result<()> {
        self.settled()?;
        if !self.held(c) {
            return Err(Error::Invalid(Invalid::Owner));
        }
        let clients = self.committed.clients & !c.0;
        let deadline =
            (clients == 0 && !self.cfg.delay.is_zero()).then(|| h.now() + self.cfg.delay);
        self.target = Owners { clients, deadline };
        self.advance(h);
        Ok(())
    }
    /// Start withdrawing idle votes once the current deadline has passed.
    /// A stale timer cannot release resources held by a new owner.
    pub fn tick<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.settled()?;
        if self.deadline().is_some_and(|at| h.now() >= at) {
            self.stop(h)?;
        }
        Ok(())
    }
    /// Start withdrawing all remaining resources immediately. Active
    /// clients must release first. Finish all pending provider requests.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.settled()?;
        if self.committed.clients != 0 {
            return Err(Error::Invalid(Invalid::Held));
        }
        self.target = Owners::STOPPED;
        self.advance(h);
        Ok(())
    }
    /// Restore a failed or cancelled transition. First recover each
    /// interrupted provider and transport. An unresolved physical vote
    /// is always reissued, even on rollback. All other completed votes
    /// remain effective. Use the original client ports throughout.
    pub fn recover<H: Diag + ?Sized>(&mut self, h: &H, how: Recovery) -> Result<()> {
        if !matches!(
            self.state,
            State::Applying | State::Changing | State::Failed
        ) {
            return Err(Error::Invalid(Invalid::Transition));
        }
        if how == Recovery::Restore {
            self.target = self.committed;
        }
        self.advance(h);
        Ok(())
    }
    fn next(&self) -> Option<Step<I>> {
        if self.state != State::Changing {
            return None;
        }
        self.cfg.next(self.remaining(), self.target.on())
    }
    /// Next operation on one bound provider. In [`State::Changing`]
    /// each successful step reduces the number of remaining physical
    /// resources. Other states have no executable step. Recover after
    /// cancellation (`Applying`) or error (`Failed`).
    pub fn pending(&self) -> Option<Vote<I>> {
        self.next().map(|s| s.vote)
    }
    fn begin<H: Diag + ?Sized>(&mut self, h: &H, s: Step<I>) {
        self.uncertain |= s.aliases;
        enter(h, &mut self.state, State::Applying);
    }
    fn complete<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        s: Step<I>,
        result: core::result::Result<(), Kind>,
    ) -> Result<()> {
        if let Err(kind) = result {
            enter(h, &mut self.state, State::Failed);
            return Err(if kind == Kind::Gone {
                Error::Gone
            } else if s.line == Line::Path {
                Error::Device(Fault::Path(kind))
            } else {
                Error::Device(Fault::Clock(s.line, kind))
            });
        }
        self.uncertain &= !s.aliases;
        if self.target.on() {
            self.granted |= s.aliases;
        } else {
            self.granted &= !s.aliases;
        }
        self.advance(h);
        Ok(())
    }
    /// Issue the next physical clock request. This borrows the transport
    /// for one call, permitting the same provider to service the fabric.
    pub async fn clock<
        B: ?Sized,
        P: clock::Provider<B, Id = I> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        b: &mut B,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        let s = self.next().ok_or(Error::Invalid(Invalid::Provider))?;
        let Vote::Clock(clock) = s.vote else {
            return Err(Error::Invalid(Invalid::Provider));
        };
        self.begin(h, s);
        let result = p
            .request(b, h, clock.id, clock.demand)
            .await
            .map_err(|e| e.bus_kind());
        self.complete(h, s, result)
    }
    /// Issue the next bandwidth request on this controller's path.
    pub async fn path<B: ?Sized, P: interconnect::Path<B> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        let s = self.next().ok_or(Error::Invalid(Invalid::Provider))?;
        let Vote::Path(bw) = s.vote else {
            return Err(Error::Invalid(Invalid::Provider));
        };
        self.begin(h, s);
        let result = p.request(b, h, bw).await.map_err(|e| e.bus_kind());
        self.complete(h, s, result)
    }
}
