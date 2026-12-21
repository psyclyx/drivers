//! Serialized host worker for panels sharing a bus with the hub.
//! linux: goog_touch_interface.c goog_pm_suspend, goog_pm_resume.
//!
//! Keep one [`Handoff`] per panel and one [`Controller`] for the bus.
//! Register one exclusive [`User`] for this worker. Fencing, wake locks,
//! slot releases, and bus and IRQ scheduling stay with the host. Reopen a
//! [`Worker`] over the same hardware and transport for each transaction.
//! Service unsolicited events on every hub notification and before host
//! reports. Route every panel transfer through [`Handoff::access`].
//!
//! A cancelled handshake can be continued by repeating the operation.
//! [`Worker::stop`] can recover interrupted electrical or vendor work.
//! After service loss, call [`Controller::invalidate`], service each
//! active panel to drain its IRQ and reestablish the transport. The next
//! ownership transition replays confirmed claims. Reactivate running
//! panels before reading again, including those owned by other users.

use crate::{Controller, Demand, Gesture, Grant, Invalid, Link, Request, User, error::BUSY};
use core::num::NonZeroU16;
use hw::{Diag, Instant, Kind, Sleep, error::BusError};
use touch::power::{self, Panel, Platform, Session, State};

/// Failure at the arbiter or the physical touchscreen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<D, P> {
    /// Touch bus negotiation, link or registration.
    Bus(crate::Error),
    /// Panel command, GPIO or power operation.
    Power(power::Error<D, P>),
}
impl<D: BusError, P: BusError> BusError for Error<D, P> {
    fn bus_kind(&self) -> Kind {
        match self {
            Self::Bus(e) => e.kind(),
            Self::Power(e) => e.bus_kind(),
        }
    }
}
impl<D, P> From<crate::Error> for Error<D, P> {
    fn from(e: crate::Error) -> Self {
        Self::Bus(e)
    }
}
impl<D, P> From<power::Error<D, P>> for Error<D, P> {
    fn from(e: power::Error<D, P>) -> Self {
        Self::Power(e)
    }
}

/// A confirmed, initialized panel. Start the wake-contact timer after
/// receiving this result. Service an asserted IRQ without waiting for an edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Active {
    /// Host ownership acknowledgement.
    pub grant: Grant,
    /// Monotonic time before vendor start or resume.
    pub claimed_at: Instant,
    /// A touch interrupt was already active when unmasked.
    pub asserted: bool,
}

/// Persistent registration, power state and interrupted transaction.
#[must_use]
pub struct Handoff {
    user: User,
    session: Session,
    budget: NonZeroU16,
    pending: Option<(Request, Demand)>,
    epoch: u64,
    revoked: bool,
}

impl Handoff {
    /// The receive budget includes one probe for an empty queue. Set it
    /// above the maximum expected burst. One probe suffices for GPIO.
    pub const fn new(user: User, budget: NonZeroU16) -> Self {
        Self {
            user,
            session: Session::new(),
            budget,
            pending: None,
            epoch: 0,
            revoked: false,
        }
    }
    /// Physical panel state. This alone conveys no host bus permission.
    pub const fn state(&self) -> State {
        self.session.state()
    }
    /// Borrow the panel bus for an active transfer or prepared maintenance.
    /// Keep the original controller and worker registration paired.
    pub fn access<'a, B: ?Sized>(
        &'a self,
        c: &'a Controller,
        bus: &'a mut B,
    ) -> crate::Result<&'a mut B> {
        if self.revoked
            || self.epoch != c.epoch()
            || !matches!(self.state(), State::Running | State::Ready)
        {
            return Err(Invalid::Ownership.into());
        }
        c.access(self.user, bus)
    }
    /// Lend bus arbitration, platform power and the gesture sink.
    pub fn worker<'a, H, L, P, F>(
        &'a mut self,
        c: &'a mut Controller,
        link: &'a mut L,
        h: &'a H,
        platform: &'a mut P,
        gesture: F,
    ) -> Worker<'a, H, L, P, F>
    where
        H: Sleep + Diag + ?Sized,
        L: Link + ?Sized,
        P: Platform + ?Sized,
        F: FnMut(Gesture),
    {
        Worker {
            panel: self,
            c,
            link,
            h,
            platform,
            gesture,
        }
    }
}

/// One serialized transaction. Dropping this borrow leaves any pending
/// ownership operation and physical state in [`Handoff`] and [`Controller`].
pub struct Worker<'a, H: ?Sized, L: ?Sized, P: ?Sized, F> {
    panel: &'a mut Handoff,
    c: &'a mut Controller,
    link: &'a mut L,
    h: &'a H,
    platform: &'a mut P,
    gesture: F,
}
impl<H, L, P, F> Worker<'_, H, L, P, F>
where
    H: Sleep + Diag + ?Sized,
    L: Link + ?Sized,
    P: Platform + ?Sized,
    F: FnMut(Gesture),
{
    async fn drain<D>(&mut self) -> Result<u16, Error<D, P::Error>> {
        let result = self
            .c
            .drain(self.link, self.h, self.panel.budget, &mut self.gesture);
        if self.c.pending().is_some() {
            return Err(BUSY.into());
        }
        if self.panel.state() == State::Running && self.panel.access(self.c, &mut ()).is_err() {
            self.panel.revoked = true;
            self.platform
                .quiesce(self.h)
                .await
                .map_err(power::Error::Platform)?;
        }
        Ok(result?)
    }
    /// Dispatch idle packets. A revoked running panel has its IRQ masked
    /// and drained, and needs [`Self::activate`] after service recovery.
    pub async fn service(&mut self) -> Result<u16, Error<Kind, P::Error>> {
        let n = self.drain().await?;
        if self.panel.revoked || self.c.state() == crate::State::Lost {
            return Err(Error::Bus(Invalid::Ownership.into()));
        }
        Ok(n)
    }

    async fn finish(&mut self) -> crate::Result<Grant> {
        let result = self.c.finish(self.link, self.h, &mut self.gesture).await;
        self.panel.pending = None;
        result
    }
    async fn negotiate<D>(&mut self, demand: Demand) -> Result<Grant, Error<D, P::Error>> {
        if let Some(grant) = self.c.begin(self.h, demand)? {
            return Ok(grant);
        }
        let req = self.c.pending().ok_or(BUSY)?;
        self.panel.pending = Some((req, demand));
        let grant = self.finish().await?;
        self.drain().await?;
        Ok(grant)
    }
    async fn change<D>(&mut self, demand: Demand) -> Result<Grant, Error<D, P::Error>> {
        let mut replay = None;
        if let Some(req) = self.c.pending() {
            self.c.check_link(self.link, self.h)?;
            let (id, old) = self.panel.pending.ok_or(BUSY)?;
            if req != id {
                return Err(BUSY.into());
            }
            let grant = self.finish().await?;
            self.drain().await?;
            if old == demand {
                return Ok(grant);
            }
            if old == Demand::Replay {
                replay = Some(grant);
            }
        } else {
            self.panel.pending = None;
            self.drain().await?;
        }
        if self.c.state() == crate::State::Lost {
            replay = Some(self.negotiate(Demand::Replay).await?);
        }
        let grant = self.negotiate(demand).await?;
        Ok(replay.filter(|g| g.owner == grant.owner).unwrap_or(grant))
    }

    /// Acquire a powered and IRQ-masked panel for host-authorized
    /// maintenance. Use [`Handoff::access`], then activate or stop.
    pub async fn prepare(&mut self) -> Result<Grant, Error<Kind, P::Error>> {
        if self.panel.state() != State::Off {
            return Err(power::Error::State.into());
        }
        let grant = self.change(Demand::Acquire(self.panel.user)).await?;
        self.panel.session.prepare(self.h, self.platform).await?;
        self.panel.epoch = self.c.epoch();
        self.panel.revoked = false;
        Ok(grant)
    }

    /// Acquire and start, resume a sleeping panel or reload a revoked
    /// running panel. No pin, power or panel command precedes a grant,
    /// except for masking and draining a revoked host interrupt.
    pub async fn activate<B: ?Sized, D: Panel<B> + ?Sized>(
        &mut self,
        device: &mut D,
        bus: &mut B,
    ) -> Result<Active, Error<D::Error, P::Error>> {
        if matches!(self.panel.state(), State::Busy | State::Wake) {
            return Err(power::Error::State.into());
        }
        let grant = self.change(Demand::Acquire(self.panel.user)).await?;
        let claimed_at = self.h.now();
        let bus = self.c.access(self.panel.user, bus)?;
        if self.panel.state() == State::Ready && self.panel.epoch != self.c.epoch() {
            return Err(Error::Bus(Invalid::Ownership.into()));
        }
        let session = &mut self.panel.session;
        let asserted = match session.state() {
            State::Off | State::Ready => session.start(device, bus, self.h, self.platform).await?,
            State::Asleep => session.resume(device, bus, self.h, self.platform).await?,
            State::Running if self.panel.revoked => {
                session.reload(device, bus, self.h, self.platform).await?
            }
            _ => return Err(power::Error::State.into()),
        };
        self.panel.epoch = self.c.epoch();
        self.panel.revoked = false;
        Ok(Active {
            grant,
            claimed_at,
            asserted,
        })
    }

    /// Restore a running sensor after an unexpected reset without
    /// releasing the bus or cycling its supplies. Release tracked contacts
    /// first. Supply a panel whose start policy performs a full reload.
    /// Service a true result immediately. If arbitration was lost, use
    /// [Self::activate] to reacquire and reload instead.
    pub async fn reload<B: ?Sized, D: Panel<B> + ?Sized>(
        &mut self,
        device: &mut D,
        bus: &mut B,
    ) -> Result<bool, Error<D::Error, P::Error>> {
        if self.panel.state() != State::Running {
            return Err(power::Error::State.into());
        }
        self.drain().await?;
        if self.panel.revoked {
            return Err(Error::Bus(Invalid::Ownership.into()));
        }
        let bus = self.c.access(self.panel.user, bus)?;
        Ok(self
            .panel
            .session
            .reload(device, bus, self.h, self.platform)
            .await?)
    }

    /// Mask and drain the IRQ, suspend the panel, select sleep pins and
    /// then release the host claim. An unsuccessful release leaves the
    /// panel asleep. Retry the release or reactivate it.
    pub async fn suspend<B: ?Sized, D: Panel<B> + ?Sized>(
        &mut self,
        device: &mut D,
        bus: &mut B,
    ) -> Result<Grant, Error<D::Error, P::Error>> {
        match self.panel.state() {
            State::Running => {
                self.drain().await?;
                if self.panel.revoked {
                    return Err(Error::Bus(Invalid::Ownership.into()));
                }
                let bus = self.c.access(self.panel.user, bus)?;
                self.panel
                    .session
                    .suspend(device, bus, self.h, self.platform)
                    .await?;
            }
            State::Asleep => {}
            _ => return Err(power::Error::State.into()),
        }
        self.change(Demand::Release(self.panel.user)).await
    }

    /// Take ownership if powered, quiesce the panel, withdraw its supplies
    /// and release the claim. Coordinate with the peer before shutting
    /// off any rail it needs for low-power reporting. On link loss keep
    /// the platform fenced and recover the link before retrying.
    pub async fn stop(&mut self) -> Result<Grant, Error<Kind, P::Error>> {
        if self.panel.state() != State::Off {
            self.change(Demand::Acquire(self.panel.user)).await?;
            self.panel
                .session
                .stop(self.h, self.platform)
                .await
                .map_err(power::Error::Platform)?;
            self.panel.revoked = false;
        }
        self.change(Demand::Release(self.panel.user)).await
    }
}
