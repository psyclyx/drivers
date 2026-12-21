//! Handoff from a charger that controls the external SMB_EN line.
//!
//! A pair shares one source, budget and grant. Clamp its input current to
//! the remaining allowance after rounding. In VBAT mode the input must
//! also fit half the remaining battery current. Only the system charger
//! regulates the float voltage. Its owner enforces voltage, SOC, thermal
//! and taper constraints and must withdraw permission on any error.
//!
//! linux: smb1398_configure_ilim, smb1398_status_change_work,
//! smb1398_div2_cp_ilim_vote_cb and smb1398_div2_cp_create_votables.
use crate::{
    Controller, Error, Fault, Invalid, Limits, Path, Plan, Pump, Request, Result, State, Status,
    Wait,
    regs::{DIV2_IREV_LATCH, EN_SLAVE, EN_SWITCHER, INPUT_USB_IN, INPUT_WLS_IN, TEMP_SHDWN},
};
use charger::{
    Load,
    secondary::{Bus, Device, Grant, Role, Supply},
};
use hw::{Bound, Diag, Sleep, wait::Paced};
use spmi::Spmi;
/// Physical connection of the converter output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Topology {
    /// VBAT. Include the converter in the battery current allocation.
    Battery,
    /// VPH. The primary still controls the entire battery current.
    System,
}
impl Topology {
    /// Role seen by the primary charger.
    pub const fn role(self) -> Role {
        match self {
            Self::Battery => Role::Battery,
            Self::System => Role::System,
        }
    }
    /// Translate the grant into a current vote, exact DACs and aggregate
    /// load. Pass `paired` only if a second converter exists and taper
    /// policy permits it. For QC3 supply the settled input current.
    pub fn plan(self, limits: Limits, paired: bool, grant: Grant) -> Result<(Request, Plan, Load)> {
        let feed = grant.feed();
        let cap = grant.remaining();
        if grant.role() != self.role() || feed.point.uv >= 14_000_000 {
            return Err(Invalid::Source.into());
        }
        let source = match feed.supply {
            Supply::Pps => Path::Pps(feed.point.ua),
            Supply::QuickCharge3 => Path::QuickCharge3(feed.point.ua),
            Supply::Wireless => Path::Wireless(feed.point.ua),
            _ => return Err(Invalid::Source.into()),
        };
        let mut request = match self {
            Self::System => Request::for_path(source, cap.input_ua),
            Self::Battery => Request::for_path(
                Path::Battery(cap.charge_ua),
                cap.input_ua.min(cap.charge_ua / 2),
            ),
        };
        request.allow_secondary = paired && feed.supply != Supply::QuickCharge3;
        let plan = limits.plan(request, paired)?;
        let input_ua = plan.primary_ua + plan.secondary_ua;
        let load = Load {
            input_ua,
            float_uv: grant.primary().float_uv,
            charge_ua: if self == Self::Battery {
                2 * input_ua
            } else {
                0
            },
        };
        if !grant.allows(load) {
            return Err(Invalid::Current.into());
        }
        Ok((request, plan, load))
    }
}
/// Temporarily borrow a pair under one primary grant. Keep the same
/// connection and pairing vote until stop. Do not use the low-level
/// permission APIs between prepare and stop.
pub struct Converter<'a> {
    /// Controller for the primary and optional second converter.
    pub controller: &'a mut Controller,
    /// Connection to the pack or system rail.
    pub topology: Topology,
    /// Taper policy permits pairing.
    pub paired: bool,
    /// Independent deadline and polling interval for each of SMB_EN
    /// propagation and switcher startup.
    pub bound: Bound,
}
fn guard(s: Status) -> Result<()> {
    let alarms = s.protection();
    if alarms != 0 {
        return Err(Fault::Protection(alarms).into());
    }
    let latch = s.fault & (DIV2_IREV_LATCH | TEMP_SHDWN);
    if latch != 0 {
        return Err(Fault::Latch(latch).into());
    }
    Ok(())
}
fn source(s: Status, grant: Grant) -> Result<()> {
    let input = if grant.feed().supply == Supply::Wireless {
        INPUT_WLS_IN
    } else {
        INPUT_USB_IN
    };
    if s.inputs & (INPUT_USB_IN | INPUT_WLS_IN) != input {
        return Err(Invalid::Source.into());
    }
    Ok(())
}
impl Converter<'_> {
    fn resolve(&self, grant: Grant) -> Result<(Request, Plan, Load)> {
        let cfg = self.controller.cfg;
        self.topology
            .plan(cfg.limits, self.paired && cfg.secondary.is_some(), grant)
    }
    fn binding(&self, grant: Grant, stage: State) -> Result<(Request, Plan)> {
        let (vote, plan, _) = self.resolve(grant)?;
        if self.controller.state() != stage || self.controller.binding != Some((grant, plan)) {
            return Err(Invalid::State.into());
        }
        Ok((vote, plan))
    }
    async fn preset(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        plan: Plan,
    ) -> Result<()> {
        let c = &mut *self.controller;
        let s = c.status(b, h, Pump::Primary).await?;
        guard(s)?;
        if s.available() || s.switching() || s.enable & (EN_SLAVE | EN_SWITCHER) != 0 {
            return Err(Invalid::Source.into());
        }
        c.primary.limit(b, h, plan.primary_ua).await?;
        if let Some(peer) = c.secondary {
            let s = c.status(b, h, Pump::Secondary).await?;
            if s.switching() || s.enable & EN_SWITCHER != 0 {
                return Err(Invalid::Secondary.into());
            }
            if plan.dual() {
                guard(s)?;
                peer.limit(b, h, plan.secondary_ua).await?;
            }
        }
        Ok(())
    }
    async fn permission(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        grant: Grant,
        plan: Plan,
    ) -> Result<()> {
        let mut poll = Paced::start(h, Wait::Permission, self.bound);
        loop {
            let s = self.controller.status(b, h, Pump::Primary).await?;
            guard(s)?;
            if s.enable & (EN_SLAVE | EN_SWITCHER) != 0 || s.limit_ua != plan.primary_ua {
                return Err(Fault::Readback(self.controller.cfg.primary).into());
            }
            if s.available() {
                source(s, grant)?;
                break poll.ready(());
            }
            poll.not_yet(s.mode).await?;
        }
        if plan.dual() {
            let s = self.controller.status(b, h, Pump::Secondary).await?;
            guard(s)?;
            if s.enable & EN_SWITCHER != 0 || s.limit_ua != plan.secondary_ua {
                return Err(Invalid::Secondary.into());
            }
        }
        Ok(())
    }
    async fn verify(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        grant: Grant,
        plan: Plan,
    ) -> Result<()> {
        let c = &mut *self.controller;
        let rev = c.detected().ok_or(Invalid::State)?;
        if c.plan() != Some(plan) {
            return Err(Invalid::State.into());
        }
        c.primary.verify(b, h, rev.primary, true).await?;
        let s = c.status(b, h, Pump::Primary).await?;
        guard(s)?;
        source(s, grant)?;
        if !s.available()
            || !s.switching()
            || s.limit_ua != plan.primary_ua
            || s.paired() != plan.dual()
            || (s.enable & EN_SLAVE != 0) != plan.dual()
        {
            return Err(Fault::Readback(c.cfg.primary).into());
        }
        if let Some(dev) = c.secondary {
            if plan.dual() {
                dev.verify(b, h, rev.secondary.ok_or(Invalid::Secondary)?, false)
                    .await?;
            }
            let s = c.status(b, h, Pump::Secondary).await?;
            if plan.dual() {
                guard(s)?;
            }
            if s.switching() != plan.dual()
                || (s.enable & EN_SWITCHER != 0) != plan.dual()
                || (plan.dual() && s.limit_ua != plan.secondary_ua)
            {
                return Err(Fault::Readback(dev.p.sid()).into());
            }
        }
        Ok(())
    }
    async fn finish(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        result: Result<()>,
    ) -> Result<()> {
        if let Err(e) = result {
            let off = self.controller.stop(b, h).await;
            return Err(if e == Error::Gone {
                e
            } else {
                off.err().unwrap_or(e)
            });
        }
        Ok(())
    }
}
impl<P: ?Sized, D: Spmi> Device<P, D> for Converter<'_> {
    type Error = Error;
    fn role(&self) -> Role {
        self.topology.role()
    }
    fn plan(&self, grant: Grant) -> Result<Load> {
        self.resolve(grant).map(|p| p.2)
    }
    async fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, P, D>,
        h: &H,
        grant: Grant,
    ) -> Result<()> {
        let (_, plan, _) = self.resolve(grant)?;
        self.controller.start(b.device, h).await?;
        let result = self.preset(b.device, h, plan).await;
        self.finish(b.device, h, result).await?;
        self.controller.binding = Some((grant, plan));
        Ok(())
    }
    async fn enable<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, P, D>,
        h: &H,
        grant: Grant,
    ) -> Result<()> {
        let (vote, plan) = self.binding(grant, State::Idle)?;
        let result = async {
            self.permission(b.device, h, grant, plan).await?;
            self.controller.apply(b.device, h, vote).await?;
            self.controller
                .wait_switching(b.device, h, self.bound)
                .await?;
            self.verify(b.device, h, grant, plan).await
        }
        .await;
        self.finish(b.device, h, result).await
    }
    async fn check<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, P, D>,
        h: &H,
        grant: Grant,
    ) -> Result<()> {
        let result = async {
            let (_, plan) = self.binding(grant, State::Enabled)?;
            self.verify(b.device, h, grant, plan).await
        }
        .await;
        self.finish(b.device, h, result).await
    }
    async fn stop<H: Sleep + Diag + ?Sized>(&mut self, b: &mut Bus<'_, P, D>, h: &H) -> Result<()> {
        self.controller.stop(b.device, h).await
    }
}
