//! Serialized DPM, WDA and DFC QMI clients on independent QRTR endpoints.
//! linux: wda_svc_config, dfc_init_service and dfc_qmi_ind_work.
use crate::{
    Control, Controller, Error, Fault, Result, Wait,
    error::{OP, PENDING, STATE, channel, frame},
};
use hw::{Clock, Diag, Sleep, wait::Paced};
use ipc::{
    Packet,
    qmi::{Channel, Step as Progress},
};
use qmi::{Header, Kind, Message, Status, dfc, dpm, wda};
/// One remote QRTR service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Service {
    /// Data Port Mapper.
    Ports,
    /// Wireless Data Administrative.
    Admin,
    /// Data Flow Control.
    Flow,
}

impl Service {
    /// Service discovery key for a given modem instance.
    pub const fn address(self, instance: u32) -> Option<qrtr::Service> {
        let (id, version) = match self {
            Self::Ports => (dpm::SERVICE, dpm::VERSION),
            Self::Admin => (wda::SERVICE, wda::VERSION),
            Self::Flow => (dfc::SERVICE, dfc::VERSION),
        };
        qrtr::Service::qmi(id, version, instance)
    }
}
/// Explicit operation. Request buffers are copied at [`Client::begin`].
#[derive(Clone, Copy, Debug)]
pub enum Request<'a> {
    /// Register or release endpoint mappings.
    Ports(dpm::Request<'a>),
    /// Negotiate or query the link and control power saving.
    Admin(wda::Request),
    /// Bind, register or query the bearer service.
    Flow(dfc::Request<'a>),
}
impl Request<'_> {
    /// Target service.
    pub const fn service(self) -> Service {
        match self {
            Self::Ports(_) => Service::Ports,
            Self::Admin(_) => Service::Admin,
            Self::Flow(_) => Service::Flow,
        }
    }
    fn write(self, b: &mut [u8], transaction: u16) -> qmi::ServiceResult<usize> {
        match self {
            Self::Ports(p) => p.write(b, transaction),
            Self::Admin(p) => p.write(b, transaction),
            Self::Flow(p) => p.write(b, transaction),
        }
    }
}
/// Successful QMI operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Completion {
    /// Port mappings opened or closed.
    Ports(bool),
    /// WDA data or operation result.
    Admin(wda::Reply),
    /// Power-save state committed to the controller.
    Power(bool),
    /// DFC binding acknowledged.
    Bound,
    /// DFC event subscription acknowledged.
    Registered,
    /// Count of modem grant records processed.
    Queried(u8),
}

/// One nonblocking endpoint operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// No packet available or request temporarily blocked.
    Idle,
    /// Request published once.
    Sent,
    /// Late reply or unsupported event.
    Ignored(Header),
    /// Flow or link indication applied.
    Flow,
    /// Loopback status indication.
    Loopback(wda::Loopback),
    /// A matched request finished.
    Complete(Completion),
}

fn check(status: Status) -> Result<()> {
    if status.is_ok() {
        Ok(())
    } else {
        Err(Error::Device(Fault::Status(status)))
    }
}
fn notice(
    service: Service,
    controller: &mut Controller<'_>,
    now: hw::Instant,
    msg: Message<'_>,
) -> Result<Step> {
    let h = msg.header;
    if h.kind == Kind::Indication {
        match (service, h.id) {
            (Service::Flow, dfc::FLOW | dfc::LINK) => {
                controller.indication(now, dfc::Indication::parse(msg).map_err(frame)?)?;
                return Ok(Step::Flow);
            }
            (Service::Admin, wda::LOOPBACK) => {
                return Ok(Step::Loopback(
                    wda::Loopback::indication(msg).map_err(frame)?,
                ));
            }
            _ => {}
        }
    }
    Ok(Step::Ignored(h))
}
// A service endpoint may live through orderly link setup and teardown.
// A DFC subscription or an outstanding request stays with one link.
#[derive(Clone, Copy)]
struct Owner {
    generation: u64,
    epoch: u64,
}
impl Owner {
    fn permits(self, current: Self, service: Service, pending: bool) -> bool {
        current.generation == self.generation
            && (current.epoch == self.epoch || (service != Service::Flow && !pending))
    }
}
/// Bind a single client to one connected packet stream. A pending task
/// and its encoded bytes live here across cancellation and timeout.
pub struct Client<T, R> {
    service: Service,
    link: Channel<T, R>,
    power: Option<bool>,
    owner: Option<Owner>,
}
impl<T: AsMut<[u8]>, R: AsMut<[u8]>> Client<T, R> {
    /// Supply independent packet storage for this endpoint.
    pub fn new(service: Service, tx: T, rx: R) -> Result<Self> {
        Ok(Self {
            service,
            link: Channel::new(tx, rx).map_err(channel)?,
            power: None,
            owner: None,
        })
    }
    /// Expected remote service.
    pub const fn service(&self) -> Service {
        self.service
    }
    /// Identity of the encoded request, if any.
    pub const fn pending(&self) -> Option<Header> {
        self.link.pending()
    }
    /// Last interrupted transaction until [Self::reset]. A transported
    /// request can have taken effect despite the missing reply.
    pub const fn interruption(&self) -> Option<ipc::qmi::Interrupted> {
        self.link.interruption()
    }
    /// Freeze this endpoint and erase packet storage on withdrawal.
    /// Keep its transaction identity until reconciling peer state.
    pub fn disconnect<H: Diag + ?Sized>(&mut self, h: &H) {
        self.link.disconnect(h);
        self.power = None;
    }
    fn check<H: Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<Owner> {
        let current = Owner {
            generation: c.generation,
            epoch: c.epoch,
        };
        if c.state() == crate::State::Failed
            || self
                .owner
                .is_some_and(|old| !old.permits(current, self.service, self.pending().is_some()))
        {
            self.disconnect(h);
            return Err(STATE);
        }
        Ok(current)
    }
    /// Prepare a request. WDA format and DPM operations may precede link
    /// start. Bind DFC only when the link uses QMI grants.
    pub fn begin<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &Controller<'_>,
        req: Request<'_>,
    ) -> Result<Header> {
        if self.service != req.service() {
            return Err(OP);
        }
        let current = self.check(h, c)?;
        let power = match req {
            Request::Admin(wda::Request::Enable(b)) => {
                c.online()?;
                if c.outstanding() {
                    return Err(PENDING);
                }
                Some(b)
            }
            Request::Flow(_) => {
                c.ready()?;
                if c.config.control != Control::Qmi {
                    return Err(OP);
                }
                None
            }
            _ => None,
        };
        let header = self
            .link
            .begin(h, |b, transaction| req.write(b, transaction))
            .map_err(channel)?;
        self.power = power;
        self.owner = Some(current);
        Ok(header)
    }
    fn complete<H: Clock + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Controller<'_>,
    ) -> Result<Completion> {
        let msg = self.link.complete(h).map_err(channel)?;
        let id = msg.header.id;
        let power = self.power.take();
        Ok(match self.service {
            Service::Ports => {
                check(qmi::status(msg, id).map_err(frame)?)?;
                Completion::Ports(id == dpm::OPEN)
            }
            Service::Admin => {
                let (status, reply) = wda::Reply::parse(msg).map_err(frame)?;
                check(status)?;
                if let Some(value) = power {
                    c.power(h, value)?;
                    Completion::Power(value)
                } else {
                    Completion::Admin(reply)
                }
            }
            Service::Flow if id == dfc::QUERY => {
                let (status, grants) = dfc::grants(msg).map_err(frame)?;
                check(status)?;
                c.queried(h.now(), grants)?;
                Completion::Queried(grants.map_or(0, |v| v.len() as u8))
            }
            Service::Flow => {
                check(qmi::status(msg, id).map_err(frame)?)?;
                if id == dfc::BIND {
                    Completion::Bound
                } else {
                    Completion::Registered
                }
            }
        })
    }
    /// Pump one endpoint action, including unsolicited indications while
    /// idle. Pending MAP acknowledgements must be drained before advancing
    /// another DFC command or committing a WDA power transition.
    pub fn step<P: Packet + ?Sized, H: Clock + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        c: &mut Controller<'_>,
    ) -> Result<Step> {
        let current = self.check(h, c)?;
        if self.service == Service::Flow {
            c.ready()?;
            if c.config.control != Control::Qmi {
                return Err(OP);
            }
        }
        self.owner = Some(current);
        if self.power.is_some() && c.outstanding() {
            return Err(PENDING);
        }
        let mut event = Ok(Step::Idle);
        let service = self.service;
        let progress = self
            .link
            .step(p, h, &mut |msg| {
                event = notice(service, c, h.now(), msg);
            })
            .map_err(channel)?;
        match progress {
            Progress::Idle | Progress::Blocked => Ok(Step::Idle),
            Progress::Sent => Ok(Step::Sent),
            Progress::Notice => event,
            Progress::Reply => self.complete(h, c).map(Step::Complete),
        }
    }
    /// Continue an exchange. If a concurrent indication queued feedback,
    /// return [`crate::Invalid::Pending`] with the request still active.
    pub async fn finish<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        c: &mut Controller<'_>,
    ) -> Result<Completion> {
        let pending = self.pending().ok_or(STATE)?;
        let mut wait = Paced::start(h, Wait::Exchange, c.config.timeouts.service);
        loop {
            match self.step(p, h, c)? {
                Step::Complete(v) => return wait.ready(Ok(v)),
                Step::Sent => {}
                _ => wait.not_yet(pending.transaction).await?,
            }
        }
    }
    /// Submit and wait for a request on its dedicated service endpoint.
    pub async fn execute<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        c: &mut Controller<'_>,
        req: Request<'_>,
    ) -> Result<Completion> {
        self.begin(h, c, req)?;
        self.finish(p, h, c).await
    }
    /// Cancel a queued request before transport acceptance.
    pub fn cancel<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.link.cancel_unsent(h).map_err(channel)?;
        self.power = None;
        Ok(())
    }
    /// Forget an old peer after draining or invalidating the endpoint.
    pub fn reset<H: Diag + ?Sized>(&mut self, h: &H) {
        self.link.reset(h);
        self.power = None;
        self.owner = None;
    }
    /// Recover the caller's packet buffers.
    pub fn into_buffers(self) -> (T, R) {
        self.link.into_buffers()
    }
}
#[cfg(kani)]
#[kani::proof]
fn service_scope_survives_only_eligible_link_changes() {
    let prior = Owner {
        generation: kani::any(),
        epoch: kani::any(),
    };
    let next = Owner {
        generation: prior.generation.wrapping_add(1),
        epoch: kani::any(),
    };
    let service = match kani::any::<u8>() {
        0 => Service::Ports,
        1 => Service::Admin,
        _ => Service::Flow,
    };
    let pending = kani::any();
    assert!(!prior.permits(next, service, pending));
    let recreated = Owner {
        epoch: prior.epoch.wrapping_add(1),
        ..prior
    };
    assert_eq!(
        prior.permits(recreated, service, pending),
        !pending && service != Service::Flow
    );
    assert!(prior.permits(prior, service, pending));
}
