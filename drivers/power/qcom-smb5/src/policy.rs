//! PMIC half of a split Type-C port.
//! linux: `smb5-lib.c`, smblib_set_prop_pd_active,
//! smblib_set_usb_pd_allowed_voltage, `drivers/usb/pd/policy_engine.c`,
//! start_src_ams and usbpd_set_psy_iio_property.
use crate::{
    Allowance, Controller, Error, Fault, Input, Invalid, Partner, Result, Rp,
    io::checked,
    regs::{ADAPTER_ALLOW, CURRSRC, RT_STS, USB_OPTIONS_1},
    secondary::{Link, State, combine},
};
use charger::pd::{Arbitration, Contract, Lines, Threshold};
use hw::{Diag, Sleep};
use spmi::Spmi;
use usb_pd::power::{Draw, Offer};

/// Adapter mode and ceiling for the primary buck. Independent direct or
/// parallel chargers must subtract their share before this calculation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Setting {
    /// PMIC adapter allowance.
    pub allowance: Allowance,
    /// Primary input current budget.
    pub input: Input,
}
pub(crate) fn limit(ma: u32, budget: u16) -> Input {
    let ma = (ma.min(u32::from(budget)) as u16) / 50 * 50;
    if ma < 50 {
        Input::Suspend
    } else {
        Input::Current(ma)
    }
}
impl Setting {
    /// Validate the offer, operating draw and SMB5 voltage range. A
    /// battery offer has a power ceiling, so use its highest voltage
    /// for the worst-case current limit. Round down to 50 mA.
    pub fn for_contract(c: Contract, budget_ma: u16, constant_current: bool) -> Result<Self> {
        if budget_ma > 5000 {
            return Err(Invalid::Limit.into());
        }
        c.request.encode(c.offer).map_err(|_| Invalid::Range)?;
        let (min, max, ma) = match (c.offer, c.request.draw) {
            (Offer::Fixed { mv, .. }, Draw::Current(i, _))
            | (Offer::Pps { .. }, Draw::Pps(mv, i)) => (mv, mv, i),
            (Offer::Variable { min, max, .. }, Draw::Current(i, _)) => (min, max, i),
            (Offer::Battery { min, max, .. }, Draw::Power(mw, _)) => (min, max, mw * 1000 / max),
            _ => return Err(Invalid::Range.into()),
        };
        if min < 3300 || max > 12000 {
            return Err(Invalid::Range.into());
        }
        let allowance = if matches!(
            c.offer,
            Offer::Fixed {
                mv: 5000 | 9000 | 12000,
                ..
            }
        ) {
            Allowance::Fixed(min as u16)
        } else {
            Allowance::for_pps(min as u16, constant_current)?
        };
        Ok(Self {
            allowance,
            input: limit(ma, budget_ma),
        })
    }
}
/// Adapter for a live charger, including physical PMIC controls. Bind
/// only after setting a thermally qualified primary budget. Zero keeps
/// the input suspended. Use [`Self::release`] after detach or PD failure.
pub struct Port<'a> {
    /// Shared charger and CC controller.
    controller: &'a mut Controller,
    agreed: Option<Contract>,
    budget_ma: u16,
    constant_current: bool,
    applied: Option<Setting>,
}
#[derive(Clone, Copy)]
enum Program {
    Fixed(crate::Charge),
    Regulated(crate::regulation::Plan, crate::oplus::Target),
}
impl<'a> Port<'a> {
    /// Reject a budget above the physical ceiling. Callers authorize
    /// the draw independently of the pack's fast-charge target.
    pub fn new(
        controller: &'a mut Controller,
        budget_ma: u16,
        constant_current: bool,
    ) -> Result<Self> {
        controller.independent()?;
        if budget_ma > controller.cfg.cap.usb_ma {
            return Err(Invalid::Limit.into());
        }
        Ok(Self {
            controller,
            budget_ma,
            constant_current,
            applied: None,
            agreed: None,
        })
    }
    /// Return the controller for out-of-band controls and drop the
    /// cached primary budget. The next confirmed contract rewrites it.
    pub fn controller(&mut self) -> &mut Controller {
        self.applied = None;
        self.agreed = None;
        self.controller
    }
    /// Change the primary share of an existing sink contract. Before
    /// lending current to a secondary, reduce this share and await the
    /// readback. Stop the secondary before restoring the full budget.
    /// A failed handoff requires explicit release or recovery.
    pub async fn budget<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        contract: Contract,
        ma: u16,
    ) -> Result<()> {
        self.controller.exclusive()?;
        if ma > self.controller.cfg.cap.usb_ma {
            return Err(Invalid::Limit.into());
        }
        if self.agreed != Some(contract) {
            return Err(Invalid::State.into());
        }
        self.budget_ma = ma;
        self.threshold(b, h, Threshold::Explicit(contract)).await
    }
    /// Stop the primary draw and restore automatic detection. Keep
    /// secondary devices off throughout this handoff.
    pub async fn release<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.controller.exclusive()?;
        self.agreed = None;
        self.applied = None;
        self.controller.suspend_usb(b, h).await?;
        self.controller
            .allowance(b, h, Allowance::Automatic)
            .await?;
        self.controller.detection(b, h, true).await
    }
    /// Read-only access leaves the explicit agreement intact.
    pub const fn primary(&self) -> &Controller {
        self.controller
    }
    /// Last confirmed agreement used to program the current budget.
    pub const fn agreement(&self) -> Option<Contract> {
        self.agreed
    }
    /// Bind the external branch to this port's explicit agreement. Lower
    /// the primary's share with `budget` before calling `Link::start`.
    pub fn secondary<'p, P: ?Sized, D: ?Sized, S: ?Sized, G: ?Sized>(
        &'p mut self,
        port: &'p charger::pd::Port,
        bus: charger::secondary::Bus<'p, P, D>,
        device: &'p mut S,
        sense: &'p mut G,
    ) -> Link<'p, P, D, S, G> {
        self.controller
            .secondary(bus, device, sense)
            .policy(port, self.agreed.zip(self.applied))
    }
    /// Update external connector protection without losing a healthy
    /// PD agreement. On a trip, terminate PD in the packet engine too.
    pub async fn monitor<
        B: Spmi + ?Sized,
        H: Sleep + Diag + ?Sized,
        A: adc::Voltage<B> + ?Sized,
    >(
        &mut self,
        b: &mut B,
        h: &H,
        adc: &mut A,
        sensors: &mut crate::connector::Monitor<'_, A::Channel>,
        pack: i32,
    ) -> Result<Option<crate::connector::Cause>> {
        let saved = (self.applied.take(), self.agreed.take());
        let result = self.controller.monitor(b, h, adc, sensors, pack).await;
        if result == Ok(None) {
            (self.applied, self.agreed) = saved;
        }
        result
    }
    /// Configure the primary share after an explicit contract. The
    /// primary is disabled during programming. Check the supply again
    /// before enabling it. The pack and thermal policy belong to the host.
    pub async fn primary_charge<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        port: &charger::pd::Port,
        charge: crate::Charge,
    ) -> Result<()> {
        self.apply_primary(b, h, port, Program::Fixed(charge)).await
    }
    /// Apply a fresh battery vote to the caller's primary JEITA plan.
    /// Use [`Self::budget`] first if the input share exceeds the vote.
    /// Both the PD contract and the vote must remain valid through enable.
    /// After a dropped update, withdraw and re-establish authorization.
    pub async fn primary_vote<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        port: &charger::pd::Port,
        plan: crate::regulation::Plan,
        target: crate::oplus::Target,
    ) -> Result<()> {
        self.apply_primary(b, h, port, Program::Regulated(plan, target))
            .await
    }
    async fn apply_primary<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        port: &charger::pd::Port,
        program: Program,
    ) -> Result<()> {
        self.controller.exclusive()?;
        let Some(
            setting @ Setting {
                input: Input::Current(ma),
                ..
            },
        ) = self.applied
        else {
            return Err(Invalid::Grant.into());
        };
        let agreement = self.agreed.ok_or(Invalid::Grant)?;
        let current = || {
            let now = h.now();
            if port.contract(now) != Some(agreement) {
                return false;
            }
            match program {
                Program::Fixed(_) => true,
                Program::Regulated(_, vote) => {
                    vote.source() == crate::oplus::Source::Pd
                        && vote.valid_at(now)
                        && u32::from(ma) * 1000 <= vote.load().input_ua
                }
            }
        };
        // Do not let cancellation leave a cached grant on a partially
        // reconfigured charger.
        self.agreed = None;
        self.applied = None;
        let result = async {
            if !current() {
                return Err(Invalid::Grant.into());
            }
            match program {
                Program::Fixed(charge) => self.controller.configure(b, h, charge).await?,
                Program::Regulated(plan, vote) => {
                    let plan = vote.plan(plan, self.controller.cfg.cap)?;
                    if !self.controller.regulated(b, h, plan).await? {
                        self.controller.regulate(b, h, plan).await?;
                    }
                }
            }
            self.controller.confirm_allowance(b, h, setting).await?;
            self.controller
                .confirm_current(b, h, (ma / 50) as u8)
                .await?;
            crate::io::expect(b, h, self.controller.active()?.usb, RT_STS, 0x3f, 0x10).await?;
            if !matches!(self.port(b, h).await?.partner, Partner::Source(_)) {
                return Err(Invalid::Port.into());
            }
            if !current() {
                return Err(Invalid::Grant.into());
            }
            self.controller.enable(b, h, true).await?;
            if !current() {
                return Err(Invalid::Grant.into());
            }
            Ok(())
        }
        .await;
        if result == Err(Error::Gone) {
            return result;
        }
        if result.is_err() {
            if self.controller.state() == crate::State::Failed {
                return combine(result, self.controller.suspend_usb(b, h).await);
            }
            return combine(result, self.withdraw(b, h).await);
        }
        self.agreed = Some(agreement);
        self.applied = Some(setting);
        Ok(())
    }
    /// Lower SMB_EN and suspend the primary immediately after losing
    /// VBUS authorization. A pending device still requires `Link::stop`.
    pub async fn withdraw<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.agreed = None;
        self.applied = None;
        let p = self.controller.active()?.usb;
        let mut result = self.controller.suspend_usb(b, h).await;
        result = combine(result, checked(b, h, p, USB_OPTIONS_1, 0x6c, 0).await);
        combine(result, checked(b, h, p, ADAPTER_ALLOW, 15, 0).await)
    }
    async fn port<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<crate::Port> {
        let port = match self.controller.port(b, h).await {
            Ok(port) => port,
            Err(err) => {
                let result = self.withdraw(b, h).await;
                return Err(if result == Err(Error::Gone) {
                    Error::Gone
                } else {
                    err
                });
            }
        };
        if port.water || port.vbus_error || port.noncompliant || port.legacy {
            self.withdraw(b, h).await?;
            if port.water {
                return Err(Fault::Water.into());
            }
            return Err(Invalid::Port.into());
        }
        Ok(port)
    }
}
impl<B: Spmi + ?Sized> Lines<B> for Port<'_> {
    type Error = Error;
    async fn arbitrate<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        op: Arbitration,
    ) -> Result<bool> {
        self.controller.permission()?;
        let port = self.port(b, h).await?;
        if (self.controller.grant().is_some() || self.applied.is_some())
            && (!matches!(port.partner, Partner::Source(_)) || op != Arbitration::Sink)
        {
            self.withdraw(b, h).await?;
            return Err(Invalid::Conflict.into());
        }
        match (op, port.partner) {
            (Arbitration::Sink, Partner::Source(rp)) => Ok(rp == Rp::A3),
            (Arbitration::Block | Arbitration::Release, Partner::PoweredCable | Partner::Sink) => {
                // In an explicit PD 3 agreement Rp is the AMS permission
                // signal. The current limit is still the accepted RDO.
                let rp = if op == Arbitration::Block {
                    Rp::A1_5
                } else {
                    Rp::A3
                };
                checked(b, h, self.controller.active()?.typec, CURRSRC, 3, rp as u8).await?;
                Ok(true)
            }
            _ => Err(Invalid::Port.into()),
        }
    }
    async fn threshold<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        setting: Threshold,
    ) -> Result<()> {
        if setting == Threshold::Transition(None) {
            return self.withdraw(b, h).await;
        }
        self.controller.permission()?;
        if let Some(grant) = self.controller.grant() {
            if self.controller.secondary_state() != State::Active {
                return Err(Invalid::Conflict.into());
            }
            let contract = match setting {
                Threshold::Transition(Some(c)) | Threshold::Explicit(c)
                    if self.agreed == Some(c) =>
                {
                    c
                }
                _ => return Err(Invalid::Conflict.into()),
            };
            let applied = Setting::for_contract(contract, self.budget_ma, self.constant_current)?;
            if self.applied != Some(applied)
                || grant.feed().point != contract.point().ok_or(Invalid::Grant)?
            {
                return Err(Invalid::Grant.into());
            }
            if !matches!(self.port(b, h).await?.partner, Partner::Source(_)) {
                self.withdraw(b, h).await?;
                return Err(Invalid::Port.into());
            }
            return Ok(());
        }
        let confirmed = self.agreed.take();
        let desired = match setting {
            Threshold::Transition(next) => {
                if let Some(c) = next {
                    let requested =
                        Setting::for_contract(c, self.budget_ma, self.constant_current)?;
                    if confirmed == Some(c) && self.applied == Some(requested) {
                        // A keepalive retains the running input and the
                        // current AICL window.
                        if !matches!(self.port(b, h).await?.partner, Partner::Source(_)) {
                            self.withdraw(b, h).await?;
                            return Err(Invalid::Port.into());
                        }
                        self.agreed = Some(c);
                        return Ok(());
                    }
                }
                self.applied = None;
                self.controller.usb(b, h, Input::Suspend).await?;
                self.controller.detection(b, h, false).await?;
                return self
                    .controller
                    .allowance(
                        b,
                        h,
                        if next.is_some() {
                            Allowance::Continuous(4000)
                        } else {
                            Allowance::Automatic
                        },
                    )
                    .await;
            }
            Threshold::Implicit => Setting {
                allowance: Allowance::Fixed(5000),
                input: limit(100, self.budget_ma),
            },
            Threshold::Explicit(c) => {
                Setting::for_contract(c, self.budget_ma, self.constant_current)?
            }
        };
        if !matches!(self.port(b, h).await?.partner, Partner::Source(_)) {
            self.withdraw(b, h).await?;
            return Err(Invalid::Port.into());
        }
        if self.applied != Some(desired) {
            self.applied = None;
            self.controller.usb(b, h, Input::Suspend).await?;
            self.controller.detection(b, h, false).await?;
            self.controller.allowance(b, h, desired.allowance).await?;
            self.controller.usb(b, h, desired.input).await?;
            self.applied = Some(desired);
        }
        if let Threshold::Explicit(c) = setting {
            self.agreed = Some(c);
        }
        Ok(())
    }
}
