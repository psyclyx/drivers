//! Transactional AP ownership and reset replay.
//! linux: touch_bus_negotiator.c register_tbn, tbn_handshaking,
//! tbn_request_bus_with_result, tbn_release_bus and tbn_aoc_reset_work.
use crate::{
    Error, Event, Fault, Gesture, Invalid, Link, Owner, Request, Result, Wait,
    error::{BUSY, STATE, USER},
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms, wait::Paced};
/// Bounded polling and completion policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Space in the outgoing queue.
    pub publication: Bound,
    /// Host acquisition response.
    pub request: Bound,
    /// Hub ownership response.
    pub release: Bound,
}

impl Timeouts {
    /// Linux waits 500 ms for acquisition or release. Use a 1 ms
    /// polling period for the packet channel instead of a receive thread.
    pub const LINUX: Self = Self {
        publication: Bound::new(ms(500), ms(1)),
        request: Bound::new(ms(500), ms(1)),
        release: Bound::new(ms(500), ms(1)),
    };
    /// GPIO level polling cadence from tbn_aoc2ap_irq_thread.
    pub const GPIO: Self = Self {
        request: Bound::new(ms(500), ms(10)),
        release: Bound::new(ms(500), ms(10)),
        ..Self::LINUX
    };
}
/// Negotiation policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Number of independent touch clients, one through 32.
    pub capacity: u8,
    /// Handshake bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's default single registration and packet policy.
    pub const LINUX: Self = Self {
        capacity: 1,
        timeouts: Timeouts::LINUX,
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No verified boot owner.
    Attached,
    /// AP owns the bus.
    Host,
    /// Coprocessor owns the bus.
    Delegated,
    /// Waiting for publication.
    Publishing,
    /// Waiting for acknowledgement.
    Waiting,
    /// Unknown ownership until resynchronized.
    Lost,
    /// All requests released.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Host => Running,
        Delegated => Running,
        Publishing => Handoff,
        Waiting => Handoff,
        Lost => Failed,
        Stopped => Stopped,
    }
}
impl State {
    const fn confirmed(mask: u32) -> Self {
        if mask == 0 {
            Self::Delegated
        } else {
            Self::Host
        }
    }
    fn owner(self) -> Option<Owner> {
        match self {
            Self::Host => Some(Owner::Host),
            Self::Delegated => Some(Owner::Hub),
            _ => None,
        }
    }
}
/// One registration on a particular negotiator. Keep the token on its
/// original controller. Each user can hold a single, idempotent request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct User {
    index: u8,
    epoch: u32,
}
impl User {
    /// Position of this user in the request mask.
    pub const fn index(self) -> u8 {
        self.index
    }
    /// One-hot Linux device mask.
    pub const fn mask(self) -> u32 {
        1 << self.index
    }
}
/// Change a logical claim or restore the last committed mask.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Demand {
    /// Obtain a host claim.
    Acquire(User),
    /// Give up one host claim.
    Release(User),
    /// Reassert the confirmed requests after a peer restart.
    Replay,
}

/// Result of one logical or physical transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Grant {
    /// Confirmed physical owner.
    pub owner: Owner,
    /// The operation changed or confirmed physical ownership.
    pub negotiated: bool,
    /// The hub reported a low-power touch wake on acquisition.
    pub woke: bool,
}

/// Progress on a previously started transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// No queue space or no incoming event.
    Blocked,
    /// Request committed to the transport.
    Published,
    /// Unrelated response discarded.
    Stale,
    /// Wake event to dispatch while waiting.
    Gesture(Gesture),
    /// Ownership confirmed.
    Done(Grant),
}

#[derive(Clone, Copy)]
struct Pending {
    request: Request,
    desired: u32,
    previous: State,
}
/// Shared touch bus arbitrator. Physical changes commit only on a
/// matching, successful acknowledgement.
#[must_use]
pub struct Controller {
    config: Config,
    binding: ipc::Binding,
    state: State,
    registered: u32,
    active: u32,
    epochs: [u32; 32],
    next: u32,
    pending: Option<Pending>,
    epoch: u64,
}
impl Controller {
    /// Reserve local bookkeeping without touching the transport.
    pub fn new(config: Config) -> Result<Self> {
        if !(1..=32).contains(&config.capacity) {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(Self {
            config,
            binding: ipc::Binding::new(),
            state: State::Attached,
            registered: 0,
            active: 0,
            epochs: [0; 32],
            next: 1,
            pending: None,
            epoch: 0,
        })
    }
    /// Current handoff stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Confirmed owner. Unavailable throughout negotiation or recovery.
    pub fn owner(&self) -> Option<Owner> {
        self.state.owner()
    }
    /// All currently registered clients.
    pub const fn registered(&self) -> u32 {
        self.registered
    }
    /// Last committed host requests, preserved through resets.
    pub const fn requested(&self) -> u32 {
        self.active
    }
    // A replay by another user must not silently re-enable panel IRQs.
    pub(crate) const fn epoch(&self) -> u64 {
        self.epoch
    }
    /// Current outstanding operation, including before publication.
    pub fn pending(&self) -> Option<Request> {
        self.pending.map(|p| p.request)
    }

    /// Register an inactive client. At boot, call [`Self::handoff`]
    /// after registering all users of an already host-owned bus.
    pub fn register(&mut self) -> Result<User> {
        if self.pending.is_some() {
            return Err(BUSY);
        }
        let i = self.registered.trailing_ones();
        if i >= u32::from(self.config.capacity) {
            return Err(Error::Invalid(Invalid::Full));
        }
        let slot = &mut self.epochs[i as usize];
        *slot = slot.checked_add(1).ok_or(Error::Invalid(Invalid::Epoch))?;
        let user = User {
            index: i as u8,
            epoch: *slot,
        };
        self.registered |= user.mask();
        Ok(user)
    }
    fn check(&self, user: User) -> Result<u32> {
        let mask = user.mask();
        if self.registered & mask == 0 || self.epochs[usize::from(user.index)] != user.epoch {
            return Err(USER);
        }
        Ok(mask)
    }
    /// Drop an inactive registration. Release the user's claim first.
    pub fn unregister(&mut self, user: User) -> Result<()> {
        let mask = self.check(user)?;
        if self.pending.is_some() || self.active & mask != 0 {
            return Err(BUSY);
        }
        self.registered &= !mask;
        Ok(())
    }
    /// Adopt externally verified boot ownership. Host handoff claims
    /// the bus on behalf of every registration, as in Linux probe.
    /// Use a real acquisition or replay if ownership is unknown.
    pub fn handoff<H: Diag + ?Sized>(&mut self, h: &H, owner: Owner) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.active = match owner {
            Owner::Host if self.registered == 0 => return Err(USER),
            Owner::Host => self.registered,
            Owner::Hub => 0,
        };
        enter(h, &mut self.state, State::confirmed(self.active));
        Ok(())
    }
    /// Associate this controller with the boot supplying the current
    /// link. A changed transport generation invalidates active access
    /// and any pending request before a shared local grant can succeed.
    /// Bind a verified initial handoff before using it across leases.
    pub fn check_link<H: Diag + ?Sized, L: Link + ?Sized>(
        &mut self,
        link: &L,
        h: &H,
    ) -> Result<()> {
        if self.binding.bind(link.boot_generation()) {
            return Ok(());
        }
        self.invalidate(h);
        Err(Error::Device(Fault::Reset))
    }
    /// Check the current boot, then borrow the bus and keep this link
    /// lease alive until the last use of the borrow. Process any queued
    /// reset events with [`Self::drain`] before accessing the device.
    pub fn access_on<'a, H: Diag + ?Sized, L: Link + ?Sized, B: ?Sized>(
        &'a mut self,
        link: &'a L,
        h: &H,
        user: User,
        bus: &'a mut B,
    ) -> Result<&'a mut B> {
        self.check_link(link, h)?;
        self.access(user, bus)
    }
    /// Borrow the bus while this user has a confirmed, active host
    /// request. The returned borrow prevents release until last use.
    /// On a fresh transport lease use [`Self::access_on`] instead.
    pub fn access<'a, B: ?Sized>(&'a self, user: User, bus: &'a mut B) -> Result<&'a mut B> {
        let mask = self.check(user)?;
        if self.state != State::Host || self.active & mask == 0 {
            return Err(Error::Invalid(Invalid::Ownership));
        }
        Ok(bus)
    }
    /// Quiesce all host access after external loss of the service.
    /// Keep the old logical claims for [`Demand::Replay`].
    pub fn invalidate<H: Diag + ?Sized>(&mut self, h: &H) {
        self.binding.reset();
        self.pending = None;
        self.epoch = self.epoch.wrapping_add(1);
        enter(h, &mut self.state, State::Lost);
    }
    /// Stop once the hub has acknowledged the final release.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.pending.is_some() || self.active != 0 {
            return Err(BUSY);
        }
        if self.state != State::Delegated {
            return Err(STATE);
        }
        self.binding.reset();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }

    /// Begin on a new link lease. Check the generation even for a
    /// change that only updates the local user mask.
    pub fn begin_on<H: Diag + ?Sized, L: Link + ?Sized>(
        &mut self,
        link: &L,
        h: &H,
        demand: Demand,
    ) -> Result<Option<Grant>> {
        self.check_link(link, h)?;
        self.begin(h, demand)
    }
    /// Begin a change. A returned grant required no physical transfer.
    /// Otherwise complete it with [`Self::step`] or [`Self::finish`].
    pub fn begin<H: Diag + ?Sized>(&mut self, h: &H, demand: Demand) -> Result<Option<Grant>> {
        if self.pending.is_some() {
            return Err(BUSY);
        }
        if self.state == State::Stopped || self.state == State::Lost && demand != Demand::Replay {
            return Err(STATE);
        }
        let desired = match demand {
            Demand::Acquire(user) => self.active | self.check(user)?,
            Demand::Release(user) => self.active & !self.check(user)?,
            Demand::Replay => self.active,
        };
        let owner = if desired == 0 {
            Owner::Hub
        } else {
            Owner::Host
        };
        if self.owner() == Some(owner) && demand != Demand::Replay {
            self.active = desired;
            return Ok(Some(Grant {
                owner,
                negotiated: false,
                woke: false,
            }));
        }
        let request = Request {
            id: self.next,
            owner,
        };
        self.next = self.next.wrapping_add(1);
        self.pending = Some(Pending {
            request,
            desired,
            previous: self.state,
        });
        enter(h, &mut self.state, State::Publishing);
        Ok(None)
    }
    /// Cancel an outstanding change. If already published, access
    /// stays blocked until the service is reconciled by replay.
    pub fn abort<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let p = self.pending.take().ok_or(STATE)?;
        if self.state == State::Publishing {
            enter(h, &mut self.state, p.previous);
        } else {
            self.invalidate(h);
        }
        Ok(())
    }
    fn event<H: Diag + ?Sized, L: Link + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
        request: Option<Request>,
    ) -> Result<Option<Event>> {
        match link.event(request) {
            Ok(Some(Event::Reset(..))) => {
                self.invalidate(h);
                Err(Error::Device(Fault::Reset))
            }
            Ok(value) => Ok(value),
            Err(e) => {
                self.invalidate(h);
                Err(e)
            }
        }
    }
    /// Service one unsolicited packet when no negotiation is pending.
    /// A peer reset revokes access and reports [`Fault::Reset`].
    pub fn poll<H: Diag + ?Sized, L: Link + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
    ) -> Result<Option<Gesture>> {
        match self.unsolicited(link, h)? {
            Some(Event::Gesture(g)) => Ok(Some(g)),
            _ => Ok(None),
        }
    }
    fn unsolicited<H: Diag + ?Sized, L: Link + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
    ) -> Result<Option<Event>> {
        self.check_link(link, h)?;
        if self.pending.is_some() {
            return Err(BUSY);
        }
        if self.state == State::Stopped {
            return Err(STATE);
        }
        self.event(link, h, None)
    }
    /// Process pending unsolicited packets including any reset behind a
    /// stale reply. The budget includes one final probe for an empty queue.
    /// Return the number consumed. A saturated budget revokes access until
    /// drained and replayed, as an unread reset can invalidate the grant.
    pub fn drain<H: Diag + ?Sized, L: Link + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
        budget: core::num::NonZeroU16,
        mut gesture: impl FnMut(Gesture),
    ) -> Result<u16> {
        for i in 0..budget.get() {
            match self.unsolicited(link, h)? {
                None => return Ok(i),
                Some(Event::Gesture(g)) => gesture(g),
                Some(_) => {}
            }
        }
        self.invalidate(h);
        Err(Error::Device(Fault::Backlog))
    }
    /// Perform at most one transport operation. Supply an external
    /// deadline for split-phase operation and abort on expiry.
    pub fn step<H: Diag + ?Sized, L: Link + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
    ) -> Result<Step> {
        self.check_link(link, h)?;
        let p = self.pending.ok_or(STATE)?;
        if self.state == State::Publishing {
            return match link.publish(p.request) {
                Ok(false) => Ok(Step::Blocked),
                Ok(true) => {
                    enter(h, &mut self.state, State::Waiting);
                    Ok(Step::Published)
                }
                Err(e) => {
                    self.invalidate(h);
                    Err(e)
                }
            };
        }
        match self.event(link, h, Some(p.request))? {
            Some(Event::Gesture(g)) => Ok(Step::Gesture(g)),
            Some(Event::Response(r)) if r.request == p.request => {
                self.pending = None;
                if r.status != 0 {
                    enter(h, &mut self.state, p.previous);
                    return Err(Error::Device(Fault::Rejected(r.status)));
                }
                self.active = p.desired;
                enter(h, &mut self.state, State::confirmed(self.active));
                Ok(Step::Done(Grant {
                    owner: p.request.owner,
                    negotiated: true,
                    woke: p.request.owner == Owner::Host && r.woke,
                }))
            }
            Some(_) => Ok(Step::Stale),
            None => Ok(Step::Blocked),
        }
    }
    /// Finish an outstanding request with bounded polling. If cancelled,
    /// call again to continue the same transaction or abort explicitly.
    pub async fn finish<H: Sleep + Diag + ?Sized, L: Link + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
        mut gesture: impl FnMut(Gesture),
    ) -> Result<Grant> {
        let req = self.pending().ok_or(STATE)?;
        let timeouts = self.config.timeouts;
        if self.state == State::Publishing {
            let mut send = Paced::start(h, Wait::Publication, timeouts.publication);
            loop {
                if self.step(link, h)? == Step::Published {
                    break send.ready(());
                }
                if let Err(e) = send.not_yet(req.id).await {
                    self.abort(h)?;
                    return Err(e.into());
                }
            }
        }
        let (what, bound) = match req.owner {
            Owner::Host => (Wait::Request, timeouts.request),
            Owner::Hub => (Wait::Release, timeouts.release),
        };
        let mut receive = Paced::start(h, what, bound);
        loop {
            match self.step(link, h)? {
                Step::Done(grant) => return receive.ready(Ok(grant)),
                Step::Gesture(g) => gesture(g),
                _ => {}
            }
            if let Err(e) = receive.not_yet(req.id).await {
                self.abort(h)?;
                return Err(e.into());
            }
        }
    }
    /// Apply a logical request, dispatching any intervening wake events.
    pub async fn change<H: Sleep + Diag + ?Sized, L: Link + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
        demand: Demand,
        gesture: impl FnMut(Gesture),
    ) -> Result<Grant> {
        if let Some(grant) = self.begin_on(link, h, demand)? {
            return Ok(grant);
        }
        self.finish(link, h, gesture).await
    }
}
