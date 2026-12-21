//! Physical role handoffs. linux: tcpm.c, DR_SWAP_CHANGE_DR,
//! PR_SWAP_START, FR_SWAP_SEND and VCONN_SWAP_START.
use super::{Decision, Phy, State, Worker};
use crate::{Fault, Invalid, Result, Wait};
use hw::{Diag, Sleep, lifecycle::enter, wait};
use usb_pd::{Revision, control};

/// Request to exchange one port role.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Swap {
    /// Data host and device.
    Data = control::DR_SWAP,
    /// Power source and sink.
    Power = control::PR_SWAP,
    /// Cable power supply.
    Vconn = control::VCONN_SWAP,
    /// Fast power role swap, after hardware detection.
    Fast = control::FR_SWAP,
}
impl Swap {
    pub(super) const fn parse(k: u8) -> Option<Self> {
        match k {
            control::DR_SWAP => Some(Self::Data),
            control::PR_SWAP => Some(Self::Power),
            control::VCONN_SWAP => Some(Self::Vconn),
            control::FR_SWAP => Some(Self::Fast),
            _ => None,
        }
    }
}
/// Bounded physical action requested during a role transition.
/// Verify voltages and debounce in the callback before returning true.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    /// Switch data role, true for host.
    Host(bool),
    /// Enable or disable VCONN on the unused CC.
    Vconn(bool),
    /// Quiesce the load and suppress disconnect discharge.
    SinkOff,
    /// Stop VBUS, verify discharge and present Rd.
    SourceOff,
    /// Verify default input power before reconnecting the sink.
    SinkOn,
    /// Present Rp and establish vSafe5V before PS_RDY.
    SourceOn,
    /// Verify autonomous fast role swap hardware is already sourcing.
    FastSource,
    /// Confirm an autonomous source-to-sink switchover.
    FastSink,
}
impl<B: ?Sized, P: Phy<B> + ?Sized, H: Sleep + Diag + ?Sized> Worker<'_, B, P, H> {
    fn check_swap(&self, kind: Swap) -> Result<()> {
        let p = &self.port;
        if kind == Swap::Fast && p.roles.revision != Revision::R3 {
            return Err(Invalid::Role.into());
        }
        let caps = if p.roles.source {
            p.cfg.source
        } else {
            p.cfg.sink
        }
        .ok_or(Invalid::Role)?
        .fixed();
        let ok = match kind {
            Swap::Power | Swap::Fast => {
                caps.dual_power() && p.cfg.sink.is_some() && p.cfg.source.is_some()
            }
            Swap::Data => caps.dual_data() && !p.in_mode(),
            Swap::Vconn => p.modal != Some(true),
        };
        if !ok {
            return Err(Invalid::Role.into());
        }
        Ok(())
    }
    async fn change(
        &mut self,
        action: Change,
        f: &mut impl AsyncFnMut(&mut P, &mut B, Change) -> bool,
    ) -> Result<()> {
        if !f(self.phy, self.b, action).await {
            return Err(Fault::Power.into());
        }
        Ok(())
    }
    async fn power_swap(
        &mut self,
        fast: bool,
        f: &mut impl AsyncFnMut(&mut P, &mut B, Change) -> bool,
    ) -> Result<()> {
        let t = self.port.cfg.timeouts;
        let start = self.now();
        self.port.contract = None;
        self.port.offers = None;
        self.port.advertised = None;
        self.port.pdp = None;
        self.port.answering_caps = None;
        self.port.changing = true;
        if self.port.roles.source {
            if fast {
                self.change(Change::FastSink, f).await?;
            } else {
                wait::delay(self.h, t.source).await;
                self.change(Change::SourceOff, f).await?;
            }
            if self.now().since(start) >= t.off.limit {
                return Err(Fault::Power.into());
            }
            self.port.roles.source = false;
            // Rd supersedes the source's collision avoidance Rp.
            self.port.blocked = false;
            self.configure().await?;
            self.control(control::PS_RDY).await?;
            self.expect(control::PS_RDY, Wait::Swap, t.on).await?;
            self.threshold(super::Threshold::Implicit).await?;
            self.change(Change::SinkOn, f).await?;
        } else {
            if !fast {
                self.threshold(super::Threshold::Transition(None)).await?;
                self.change(Change::SinkOff, f).await?;
            }
            self.expect(control::PS_RDY, Wait::Swap, t.off).await?;
            let ramp = self.now();
            self.change(
                if fast {
                    Change::FastSource
                } else {
                    Change::SourceOn
                },
                f,
            )
            .await?;
            if self.now().since(ramp) >= t.on.limit {
                return Err(Fault::Power.into());
            }
            self.port.roles.source = true;
            self.configure().await?;
            self.control(control::PS_RDY).await?;
            wait::delay(self.h, t.start).await;
        }
        self.port.seq[0].reset();
        self.port.changing = false;
        Ok(())
    }
    async fn switch(
        &mut self,
        kind: Swap,
        f: &mut impl AsyncFnMut(&mut P, &mut B, Change) -> bool,
    ) -> Result<()> {
        self.port.negotiating = true;
        match kind {
            Swap::Data => {
                let host = !self.port.roles.host;
                self.change(Change::Host(host), f).await?;
                self.port.invalidate_mode();
                self.port.roles.host = host;
                self.configure().await?;
            }
            Swap::Vconn => {
                let t = self.port.cfg.timeouts;
                let start = self.now();
                if self.port.vconn {
                    self.expect(control::PS_RDY, Wait::Swap, t.vconn).await?;
                    self.change(Change::Vconn(false), f).await?;
                    self.port.vconn = false;
                } else {
                    self.change(Change::Vconn(true), f).await?;
                    if self.now().since(start) >= t.vconn.limit {
                        return Err(Fault::Power.into());
                    }
                    self.port.vconn = true;
                    self.control(control::PS_RDY).await?;
                    wait::delay(self.h, t.stable).await;
                }
                self.port.seq[1].reset();
                self.port.seq[2].reset();
            }
            Swap::Power | Swap::Fast => self.power_swap(kind == Swap::Fast, f).await?,
        }
        self.port.negotiating = false;
        Ok(())
    }
    /// Initiate a role swap. A fast swap is only legal in response to
    /// the PHY interrupt and must be serviced immediately. For a normal
    /// swap the caller first quiesces alternate modes and checks policy.
    pub async fn swap(
        &mut self,
        kind: Swap,
        f: &mut impl AsyncFnMut(&mut P, &mut B, Change) -> bool,
    ) -> Result<()> {
        self.check_swap(kind)?;
        if kind == Swap::Fast {
            if self.port.state != State::Fast || self.port.roles.source {
                return Err(Invalid::State.into());
            }
            enter(self.h, &mut self.port.state, State::Busy);
            self.port.negotiating = true;
        } else {
            if self.port.contract.is_none() {
                return Err(Invalid::State.into());
            }
            self.begin(true)?;
        }
        let result = async {
            if kind != Swap::Fast {
                self.initiate().await?;
            }
            self.control(kind as u8).await?;
            self.expect(
                control::ACCEPT,
                Wait::Response,
                self.port.cfg.timeouts.response,
            )
            .await?;
            self.switch(kind, f).await
        }
        .await;
        self.end(result).await
    }
    /// Respond to [`super::Event::Swap`]. Refuse unsupported swaps
    /// explicitly. The caller authorizes the physical fast swap in
    /// advance, including autonomous source-to-sink switching.
    pub async fn answer_swap(
        &mut self,
        decision: Decision,
        f: &mut impl AsyncFnMut(&mut P, &mut B, Change) -> bool,
    ) -> Result<()> {
        let kind = self.port.swap.ok_or(Invalid::State)?;
        if decision == Decision::Accept {
            self.check_swap(kind)?;
            if self.port.contract.is_none() || (kind == Swap::Fast && !self.port.roles.source) {
                return Err(Invalid::Role.into());
            }
        }
        self.begin(false)?;
        self.port.swap = None;
        let result = async {
            self.control(decision.control()).await?;
            if decision == Decision::Accept {
                self.switch(kind, f).await?;
            }
            Ok(())
        }
        .await;
        self.end(result).await
    }
}
