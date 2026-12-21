//! Remote DSP-owned manager, active vote and deferred sleep.
//!
//! linux: drivers/slimbus/slim-msm.c msm_slim_qmi_init,
//! msm_slim_qmi_power_request and msm_slim_qmi_deferred_status_req.
//! qcom-ngd-ctrl.c qcom_slim_qmi_init specifies the remote role.
use crate::{Error, Fault, Invalid, Result, Wait};
use hw::{Bound, Diag, Kind, Sleep, error::BusError, wait::Paced};
use ipc::{
    Packet,
    qmi::{self as channel, Channel, State, Step},
};
use qmi::{
    Header, Message,
    slimbus::{self as service, Mode, Power as Vote, Request, Response},
};

/// Runtime or system sleep.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Suspend {
    /// Wait for the inactive-vote response.
    Runtime,
    /// Publish now, recover both power and deferred-status replies on wake.
    Deferred,
}

type Link = Channel<[u8; service::REQUEST], [u8; service::REPLY]>;
const DEFER: Request = Request::Power {
    power: Vote::Inactive,
    response: Some(Response::Deferred),
};

#[derive(Debug)]
struct Deferred {
    auxiliary: Header,
    published: bool,
    status: Option<Result<()>>,
    power: Option<Result<()>>,
}

/// Session on one connected QMI service port. Keep that port bound until
/// all pending requests retire. Cancellation preserves publication state.
#[must_use]
pub struct Power {
    id: u8,
    bound: Bound,
    link: Link,
    pending: Option<Request>,
    deferred: Option<Deferred>,
    selected: bool,
    vote: Option<Vote>,
}

fn channel_error(e: channel::Error) -> Error {
    match e {
        channel::Error::Gone => Error::Gone,
        channel::Error::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: Wait::Qmi,
            timeout,
        },
        other => Fault::Service(other.kind()).into(),
    }
}
fn transport_error(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Service(k).into(),
    }
}
fn status(m: Message<'_>) -> Result<()> {
    let s = service::status(m).map_err(|_| Fault::Malformed)?;
    if !s.is_ok() {
        return Err(Fault::Status(s.error).into());
    }
    Ok(())
}
impl Power {
    /// Bind the numbered satellite. Selection uses the upper seven bits
    /// as the hardware instance number.
    pub fn new(id: u8, bound: Bound) -> Result<Self> {
        if bound.poll.is_zero() {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            id,
            bound,
            link: Channel::new([0; service::REQUEST], [0; service::REPLY])
                .map_err(channel_error)?,
            pending: None,
            deferred: None,
            selected: false,
            vote: Some(Vote::Inactive),
        })
    }
    /// Hardware controller number.
    #[must_use]
    pub const fn id(&self) -> u8 {
        self.id
    }
    /// Transaction deadline.
    #[must_use]
    pub const fn bound(&self) -> Bound {
        self.bound
    }
    /// True when an active vote is confirmed and no release is pending.
    #[must_use]
    pub const fn active(&self) -> bool {
        matches!(self.vote, Some(Vote::Active)) && self.pending.is_none()
    }
    /// Service request retained across interruption.
    #[must_use]
    pub const fn pending(&self) -> Option<Request> {
        self.pending
    }
    fn begin(&mut self, h: &(impl Diag + ?Sized), q: Request) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        self.link
            .begin(h, |dst, txn| q.write(dst, txn))
            .map_err(channel_error)?;
        self.pending = Some(q);
        if q == DEFER {
            self.deferred = Some(Deferred {
                auxiliary: self.link.auxiliary(service::DEFERRED_STATUS),
                published: false,
                status: None,
                power: None,
            });
        }
        Ok(())
    }
    pub(crate) fn queued(&self) -> bool {
        self.link.state() == State::Queued
    }
    /// Cancel only a request still blocked on local transmit space.
    pub fn cancel_queued(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.link.state() != State::Queued {
            return Err(Invalid::State.into());
        }
        self.link.cancel_unsent(h).map_err(channel_error)?;
        self.pending = None;
        self.deferred = None;
        Ok(())
    }
    /// Acquire the DSP master role, then vote active. A repeated call
    /// first reconciles a previous operation without publishing it twice.
    pub async fn acquire<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        self.settle(p, h).await?;
        if !self.selected {
            // Mode describes the DSP. The application processor is a satellite.
            self.begin(
                h,
                Request::Select {
                    instance: u32::from(self.id >> 1),
                    mode: Some(Mode::Master),
                },
            )?;
            self.settle(p, h).await?;
        }
        if !self.active() {
            self.begin(
                h,
                Request::Power {
                    power: Vote::Active,
                    response: None,
                },
            )?;
            self.settle(p, h).await?;
        }
        Ok(())
    }
    /// Check the remote framer before a domain transition.
    pub async fn check_framer<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        let prior = self.pending;
        self.settle(p, h).await?;
        if !self.active() {
            return Err(Invalid::State.into());
        }
        if prior == Some(Request::CheckFramer) {
            return Ok(());
        }
        self.begin(h, Request::CheckFramer)?;
        self.settle(p, h).await
    }
    /// Release the current vote. A deferred release retains the request
    /// until [`Self::settle`] or the next acquisition.
    pub async fn release<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        mode: Suspend,
    ) -> Result<()> {
        if mode == Suspend::Deferred && self.pending == Some(DEFER) {
            return self.publish(p, h).await;
        }
        self.settle(p, h).await?;
        if self.vote == Some(Vote::Inactive) {
            return Ok(());
        }
        match mode {
            Suspend::Runtime => {
                self.begin(
                    h,
                    Request::Power {
                        power: Vote::Inactive,
                        response: None,
                    },
                )?;
                self.settle(p, h).await
            }
            Suspend::Deferred => {
                self.begin(h, DEFER)?;
                self.publish(p, h).await
            }
        }
    }

    // A deferred vote is published exactly once, even if the packet
    // endpoint was initially backpressured.
    async fn publish<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Qmi, self.bound);
        while self.link.state() == State::Queued {
            if self.link.step(p, h, &mut |_| {}).map_err(channel_error)? != Step::Sent {
                wait.not_yet(service::POWER).await?;
            }
        }
        if self.link.state() == State::Failed {
            return Err(Fault::Service(Kind::Device).into());
        }
        wait.ready(Ok(()))
    }
    /// Finish the previous operation, including an interrupted or
    /// timed-out one. Either deferred response can arrive first.
    pub async fn settle<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        let Some(q) = self.pending else {
            return Ok(());
        };
        if q == DEFER {
            self.publish(p, h).await?;
            return self.finish_deferred(p, h).await;
        }
        let reply = self
            .link
            .finish(p, h, self.bound, &mut |_| {})
            .await
            .map_err(channel_error)?;
        self.pending = None;
        let outcome = status(reply);
        if matches!(q, Request::Power { .. }) && outcome == Err(Fault::Malformed.into()) {
            // A malformed power reply leaves the vote unknown. Neither
            // acquire nor release can be elided until a confirmed vote.
            self.vote = None;
        }
        outcome?;
        match q {
            Request::Select { .. } => self.selected = true,
            Request::Power { power, .. } => self.vote = Some(power),
            Request::CheckFramer | Request::DeferredStatus => {}
        }
        Ok(())
    }
    async fn finish_deferred<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        let d = self.deferred.as_mut().ok_or(Invalid::State)?;
        let mut request = [0; service::REQUEST];
        let len = Request::DeferredStatus
            .write(&mut request, d.auxiliary.transaction)
            .map_err(|_| Invalid::Message)?;
        let mut wait = Paced::start(h, Wait::Qmi, self.bound);
        loop {
            if !d.published {
                d.published = p.try_send(&request[..len]).map_err(transport_error)?;
            }
            let step = self
                .link
                .step(p, h, &mut |message| {
                    if d.published && message.header.matches(d.auxiliary) && d.status.is_none() {
                        d.status = Some(status(message));
                    }
                })
                .map_err(channel_error)?;
            if step == Step::Reply {
                d.power = Some(status(self.link.complete(h).map_err(channel_error)?));
            }
            if let (Some(check), Some(vote)) = (d.status, d.power) {
                match vote {
                    Ok(()) => self.vote = Some(Vote::Inactive),
                    Err(Error::Device(Fault::Malformed)) => self.vote = None,
                    Err(_) => {}
                }
                self.pending = None;
                self.deferred = None;
                return wait.ready(check.and(vote));
            }
            wait.not_yet(service::DEFERRED_STATUS).await?;
        }
    }
    /// Clear local bookkeeping after the old DSP and service have been
    /// externally reset and their transport is quiescent.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.link.reset(h);
        self.selected = false;
        self.vote = Some(Vote::Inactive);
        self.pending = None;
        self.deferred = None;
    }
}
