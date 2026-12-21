//! Applying battery and system limits to a dedicated input.
use super::{Decision, INTERVAL, Observation, Session, Source, Stop, Target};
use crate::{
    Cap, Charger, Controller, Error, Fault, Invalid, Result,
    error::bus,
    io::checked,
    regs::{TCCC_TERM, USB_LIMIT},
    regulation::Plan,
};
use hw::{Diag, Sleep};
use spmi::Spmi;

impl Target {
    /// Limit all three JEITA profiles to the aggregate battery vote.
    /// A smaller primary share in the caller's plan is preserved. Reject
    /// a float reduction that would invalidate a voltage recharge trip.
    pub fn plan(self, mut plan: Plan, cap: Cap) -> Result<Plan> {
        plan.validate(cap)?;
        let current = (self.load.charge_ua / 50_000).min(160) as u16 * 50;
        let float = (self.load.float_uv / 10_000).min(479) as u16 * 10;
        for charge in [&mut plan.normal, &mut plan.cool, &mut plan.warm] {
            charge.current_ma = charge.current_ma.min(current);
            charge.float_mv = charge.float_mv.min(float);
        }
        plan.validate(cap)?;
        Ok(plan)
    }
}

impl Controller {
    /// Program the analog taper threshold before installing a profile.
    /// linux: smbchg_term_current_set. Preserve the configured termination
    /// source. The software full detector uses the unrounded value.
    /// Leaves charging off with the prior profile invalidated.
    pub async fn taper_current<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        ma: u16,
    ) -> Result<u16> {
        let page = self.independent()?.charger;
        if !(50..=750).contains(&ma) {
            return Err(Invalid::Limit.into());
        }
        let code = (ma / 50) as u8;
        self.begin(b, h).await?;
        let result = checked(b, h, page, TCCC_TERM, 15, code).await;
        self.finish(h, result, None)?;
        Ok(u16::from(code) * 50)
    }

    // Never raise the existing input limit on the basis of gauge data.
    async fn retain_input<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        ua: u32,
    ) -> Result<u8> {
        let usb = self.active()?.usb;
        let old = usb.byte(b, h, USB_LIMIT).await.map_err(bus)?;
        self.confirm_current(b, h, old).await?;
        let cap = (self.cfg.cap.usb_ma / 50) as u8;
        let code = u32::from(old.min(cap)).min(ua / 50_000) as u8;
        if code == 0 {
            return Err(Invalid::Limit.into());
        }
        if code != old {
            checked(b, h, usb, USB_LIMIT, 255, code).await?;
        }
        Ok(code)
    }
}

impl Session<'_> {
    /// Run one primary-only DCP update. First use [`Controller::thermal`]
    /// and [`Controller::qualify`]. Pass the remaining authorized budget
    /// after all other loads. This path only lowers the input limit. A
    /// higher current requires renewed qualification.
    ///
    /// A full, hot or cold pack stops charging while retaining the source.
    /// Missing permission, a source fault or a transfer failure requires
    /// input recovery. Finish [`Controller::stop`] after interruption and
    /// recheck the attachment before starting again.
    pub async fn dedicated<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller,
        b: &mut B,
        h: &H,
        sample: Observation,
        plan: Plan,
    ) -> Result<Decision> {
        c.independent()?;
        let result = async {
            let now = h.now();
            if sample.at > now || now.since(sample.at) >= INTERVAL {
                return Err(Invalid::State.into());
            }
            if !(4_000_000..=5_500_000).contains(&sample.vbus_uv) {
                return Err(Fault::Voltage(sample.vbus_uv).into());
            }
            c.check_dcp(b, h).await?;
            let feedback = c.feedback(b, h).await?;
            let choice = self.update(sample, Source::Bc(Charger::Dcp), feedback)?;
            if matches!(
                choice,
                Decision::Stop(Stop::Supply | Stop::Permission | Stop::Removed)
            ) {
                c.halt_input(b, h, false).await?;
                return Ok(choice);
            }
            let Decision::Charge(target) = choice else {
                c.begin(b, h).await?;
                c.finish(h, Ok(()), None)?;
                let load = sample.authorized.ok_or(Invalid::Grant)?;
                c.retain_input(b, h, load.input_ua).await?;
                return Ok(choice);
            };
            let plan = target.plan(plan, c.cfg.cap)?;
            let code = c.retain_input(b, h, target.load.input_ua).await?;
            if !c.regulated(b, h, plan).await? {
                c.regulate(b, h, plan).await?;
            }
            c.check_dcp(b, h).await?;
            c.confirm_current(b, h, code).await?;
            if !target.valid_at(h.now()) {
                return Err(Invalid::State.into());
            }
            c.enable(b, h, true).await?;
            if !target.valid_at(h.now()) {
                return Err(Invalid::State.into());
            }
            Ok(choice)
        }
        .await;
        match result {
            Ok(value) => Ok(value),
            Err(Error::Gone) => Err(Error::Gone),
            Err(e) => {
                if c.halt_input(b, h, false).await == Err(Error::Gone) {
                    return Err(Error::Gone);
                }
                Err(e)
            }
        }
    }
}
