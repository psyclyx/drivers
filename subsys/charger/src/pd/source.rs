//! Source role. The physical supply remains under platform control.
use super::{Contract, Event, Phy, Worker};
use crate::{Fault, Invalid, Result, Wait, error::peer};
use hw::{Diag, Sleep, wait};
use usb_pd::{Frame, Message, Sop, caps::Rdo, control, data};

/// Decision after validating an incoming Request or Swap.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Decision {
    /// Supply and cable limits permit the requested action.
    Accept,
    /// Permanently unavailable.
    Reject,
    /// Temporary holdoff.
    Wait,
}
impl Decision {
    pub(super) const fn control(self) -> u8 {
        match self {
            Self::Accept => control::ACCEPT,
            Self::Reject => control::REJECT,
            Self::Wait => control::WAIT,
        }
    }
}
impl<B: ?Sized, P: Phy<B> + ?Sized, H: Sleep + Diag + ?Sized> Worker<'_, B, P, H> {
    pub(super) async fn propose(&mut self, m: Message) -> Result<Event> {
        if self.port.proposal.is_some() {
            return Err(Fault::Protocol.into());
        }
        let advertised = self.port.advertised.ok_or(Fault::Protocol)?;
        let Ok(rdo) = Rdo::parse(&m, &advertised) else {
            self.control(control::REJECT).await?;
            return Ok(Event::InvalidRequest);
        };
        let request = rdo.request;
        let c = Contract {
            offer: advertised.offer(request.position).map_err(peer)?,
            request,
        };
        self.port.proposal = Some(c);
        self.port.proposal_at = self.now();
        Ok(Event::Request(c))
    }
    /// Advertise local capabilities and wait for the partner's first
    /// request. Reject an invalid RDO automatically. Decide a valid
    /// proposal immediately with [`Self::answer`].
    pub async fn advertise(&mut self) -> Result<Event> {
        if !self.port.roles.source {
            return Err(Invalid::Role.into());
        }
        self.begin(true)?;
        let result = async {
            self.initiate().await?;
            self.capabilities(true).await?;
            let m = self
                .reply(Wait::Response, self.port.cfg.timeouts.response)
                .await?;
            if m.header().kind != data::REQUEST || m.count() == 0 || m.is_extended() {
                return self.defer(Frame {
                    message: m,
                    target: Sop::Partner,
                });
            }
            self.propose(m).await
        }
        .await;
        if matches!(result, Ok(Event::Request(_))) {
            self.finish(result)
        } else {
            self.end(result).await
        }
    }
    /// Respond to a previously validated proposal. The bounded `apply`
    /// callback must switch and verify the physical supply before
    /// returning true. It runs only after Accept and the transition
    /// delay. A failed or late callback suppresses PS_RDY.
    pub async fn answer(
        &mut self,
        decision: Decision,
        apply: &mut impl AsyncFnMut(&mut B, Contract) -> bool,
    ) -> Result<()> {
        let c = self.port.proposal.ok_or(Invalid::State)?;
        self.begin(false)?;
        let result = async {
            let t = self.port.cfg.timeouts;
            if self.now().since(self.port.proposal_at) >= t.response.limit {
                return Err(Fault::Protocol.into());
            }
            self.port.proposal = None;
            self.control(decision.control()).await?;
            if decision != Decision::Accept {
                return Ok(());
            }
            self.port.negotiating = true;
            let start = self.now();
            wait::delay(self.h, t.source).await;
            if !apply(self.b, c).await || self.now().since(start) >= t.power.limit {
                return Err(Fault::Power.into());
            }
            self.control(control::PS_RDY).await?;
            self.establish(c, self.port.proposal_at);
            // linux: tcpm_ams_finish. Advertise SinkTxOK upon entering
            // source ready, including after the first explicit contract.
            self.port.blocked = self.port.roles.revision == usb_pd::Revision::R3;
            Ok(())
        }
        .await;
        self.end(result).await
    }
}
