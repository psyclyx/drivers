//! Sink discovery, explicit contracts and direct charge source adapter.
use super::{Contract, Phy, Port, State, Worker};
use crate::{
    Envelope, Error, Fault, Invalid, Mode, Point, Result, Source, Wait,
    error::{local, peer},
};
use hw::{Diag, Sleep};
use usb_pd::{
    Frame, Message, Sop, caps, control, data,
    power::{Draw, Offer, Request},
};

impl<B: ?Sized, P: Phy<B> + ?Sized, H: Sleep + Diag + ?Sized> Worker<'_, B, P, H> {
    pub(super) fn remember(&mut self, m: Message) -> Result<()> {
        if !m.header().roles.source || m.header().kind != data::SOURCE_CAP {
            return Err(Fault::Protocol.into());
        }
        caps::first(&m).map_err(peer)?;
        self.port.offers = Some(m);
        self.port.answering_caps = Some(self.now());
        self.port.pdp = None;
        self.port.retry = hw::Instant::ZERO;
        Ok(())
    }
    /// Wait for the initial unsolicited source advertisement or request
    /// a fresh one on an existing attachment. An early packet can also
    /// be consumed via [`Self::poll`].
    pub async fn discover(&mut self, request: bool) -> Result<Message> {
        if self.port.roles.source {
            return Err(Invalid::Role.into());
        }
        self.begin(request)?;
        let result = async {
            if self.port.deferred.is_some() {
                return Err(Invalid::Pending.into());
            }
            if request {
                self.initiate().await?;
                self.control(control::GET_SOURCE_CAP).await?;
            }
            let m = self
                .reply(Wait::Capabilities, self.port.cfg.timeouts.caps)
                .await?;
            if m.count() == 0 || m.header().kind != data::SOURCE_CAP || m.is_extended() {
                return self.defer(Frame {
                    target: Sop::Partner,
                    message: m,
                });
            }
            self.remember(m)?;
            Ok(m)
        }
        .await;
        self.end(result).await
    }
    /// Negotiate a specific RDO. Do not draw any additional current
    /// until this method confirms PS_RDY. Put the load in standby before
    /// changing voltage. Wait and Reject preserve an earlier contract.
    pub async fn request(&mut self, request: Request) -> Result<Contract> {
        let contract = self.port.validate(request)?;
        if self.now() < self.port.retry {
            return Err(Invalid::Retry.into());
        }
        self.begin(true)?;
        let result = async {
            let port = &self.port;
            let msg = port
                .offers
                .ok_or(Invalid::State)?
                .request(self.header(Sop::Partner, data::REQUEST)?, request)
                .map_err(local)?;
            let t = port.cfg.timeouts;
            if port
                .answering_caps
                .is_none_or(|at| self.now().since(at) >= t.response.limit)
            {
                self.initiate().await?;
            }
            // linux: tcpm_pd_send_request. The source can adjust VBUS
            // as soon as it has sent Accept, ahead of PS_RDY.
            self.threshold(super::Threshold::Transition(Some(contract)))
                .await?;
            let start = self.now();
            self.send(Sop::Partner, msg).await?;
            self.port.answering_caps = None;
            let response = self
                .expect(control::ACCEPT, Wait::Response, t.response)
                .await;
            match response {
                Ok(()) => {}
                Err(e @ Error::Device(Fault::Reject | Fault::Wait | Fault::Soft)) => return Err(e),
                Err(e) => {
                    self.port.negotiating = true;
                    return Err(e);
                }
            }
            self.port.negotiating = true;
            self.expect(control::PS_RDY, Wait::Power, t.power).await?;
            self.threshold(super::Threshold::Explicit(contract)).await?;
            self.establish(contract, start);
            Ok(contract)
        }
        .await;
        if !self.port.negotiating
            && matches!(
                result,
                Err(Error::Device(
                    Fault::Wait | Fault::Reject | Fault::Soft | Fault::Failed | Fault::Discard
                ))
            )
        {
            let setting = self
                .port
                .contract
                .map_or(super::Threshold::Implicit, super::Threshold::Explicit);
            if let Err(e) = self.threshold(setting).await {
                return self.finish(Err(e));
            }
        }
        self.end(result).await
    }
    /// Check the physical link and renew a PPS agreement before its
    /// deadline. An unsolicited message remains available via [`Self::poll`].
    /// The caller must issue a new RDO if a fresh advertisement arrives.
    pub async fn maintain(&mut self) -> Result<Contract> {
        self.begin(true)?;
        let result = async {
            if let Some(f) = self.read().await? {
                return self.defer(f);
            }
            self.port.contract.ok_or(Invalid::State.into())
        }
        .await;
        let c = self.finish(result)?;
        if self.port.refresh_at().is_some_and(|t| self.now() >= t) {
            return self.request(c.request).await;
        }
        Ok(c)
    }
}
/// Adapt a negotiated sink to the direct charge supply interface.
/// Recreate this borrow around a converter operation to share the PHY
/// with the port's event handler.
pub struct Pps<'a, P: ?Sized> {
    port: &'a mut Port,
    phy: &'a mut P,
    position: u8,
    fixed: Request,
}
impl<'a, P: ?Sized> Pps<'a, P> {
    /// Validate both the programmable range and the backup fixed PDO.
    pub fn new(port: &'a mut Port, phy: &'a mut P, position: u8, fixed: Request) -> Result<Self> {
        port.envelope(position)?;
        let c = port.validate(fixed)?;
        if !matches!(c.offer, Offer::Fixed { .. }) || !matches!(fixed.draw, Draw::Current(..)) {
            return Err(Invalid::Limits.into());
        }
        Ok(Self {
            port,
            phy,
            position,
            fixed,
        })
    }
    /// Check whether a previous attempt left a usable contract.
    pub const fn state(&self) -> State {
        self.port.state
    }
}
impl<B: ?Sized, P: Phy<B> + ?Sized> Source<B> for Pps<'_, P> {
    type Error = Error;
    fn envelope(&self) -> Result<Envelope> {
        self.port.envelope(self.position)
    }
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: Mode,
    ) -> Result<Point> {
        let request = match mode {
            Mode::Fixed => self.fixed,
            Mode::Programmable(p) => self.port.programmable(self.position, p)?,
        };
        let c = self.port.worker(self.phy, b, h).request(request).await?;
        c.point().ok_or(Fault::Power.into())
    }
    async fn check<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<Point> {
        let c = self.port.worker(self.phy, b, h).maintain().await?;
        if !c.pps() || c.request.position != self.position {
            return Err(Fault::Power.into());
        }
        c.point().ok_or(Fault::Power.into())
    }
}
