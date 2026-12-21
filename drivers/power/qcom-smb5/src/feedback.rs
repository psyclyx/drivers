//! Gauge-facing charger feedback.
//! linux: smb5-iio.c, PSY_IIO_FORCE_RECHARGE, smb5-lib.c,
//! smblib_get_prop_batt_charge_done, smblib_get_prop_input_current_limited,
//! smb5_high_duty_cycle_irq_handler and smblib_set_prop_rechg_soc_thresh.
use crate::{
    Controller, Invalid, Phase, Recharge, Result,
    error::bus,
    io::{checked, expect},
    regs::{CHG_ENABLE, CHG_PAUSE, CHGR_CFG2, RECHARGE_SOC},
    secondary::State,
};
use charger::secondary::Role;
use hw::{Diag, Instant, Sleep};
use spmi::Spmi;

pub mod termination;

/// One gauge update. Hardware charge termination is independent of
/// full-state estimation by a battery management service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Feedback {
    /// Hardware termination state.
    pub done: bool,
    /// Soft input current limit or recent high duty cycle interrupt.
    pub limited: bool,
    /// Recharge threshold in percent, if SOC mode is active.
    pub recharge: Option<u8>,
    /// Confirmed SMB_EN topology.
    pub secondary: Option<Role>,
}
pub(crate) const fn percent(code: u8) -> u8 {
    ((code as u16 * 100 + 127) / 255) as u8
}
impl Controller {
    /// Latch a high duty cycle IRQ and return the deadline to unmask it.
    /// The host owns interrupt acknowledgement and timer service.
    pub fn high_duty_irq(&mut self, now: Instant) -> Result<Instant> {
        self.active()?;
        let at = now.saturating_add(self.cfg.timeouts.high_duty);
        self.high_duty = Some(at);
        Ok(at)
    }
    pub(crate) fn limited(&self, now: Instant, aicl: u8) -> bool {
        aicl & 64 != 0 || self.high_duty.is_some_and(|until| now < until)
    }
    /// Read gauge feedback on the same worker as charger events.
    pub async fn feedback<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Feedback> {
        let p = self.active()?.charger;
        let status = self.status(b, h).await?;
        let mode = p.byte(b, h, CHGR_CFG2).await.map_err(bus)?;
        let recharge = if mode & 6 == 6 {
            let code = p.byte(b, h, RECHARGE_SOC).await.map_err(bus)?;
            Some(percent(code))
        } else {
            None
        };
        Ok(Feedback {
            done: status.phase == Phase::Terminated,
            limited: self.limited(h.now(), status.aicl),
            recharge,
            secondary: self
                .grant()
                .filter(|_| self.secondary_state() == State::Active)
                .map(charger::secondary::Grant::role),
        })
    }
    /// Update an installed SOC-mode profile without changing the
    /// comparator source. Preserve the physical fast-charge limits.
    /// A failed or cancelled update invalidates the cached profile. Read
    /// live feedback and reconfigure before the next charge cycle.
    pub async fn recharge_percent<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        percent: u8,
    ) -> Result<()> {
        let p = self.exclusive()?.charger;
        let next = Recharge::Percent(percent);
        let code = next.code()?;
        let mut charge = self.profile.ok_or(Invalid::Profile)?;
        if !matches!(charge.recharge, Recharge::Percent(_)) {
            return Err(Invalid::Conflict.into());
        }
        self.profile = None;
        expect(b, h, p, CHGR_CFG2, 6, 6).await?;
        checked(b, h, p, RECHARGE_SOC, 255, code as u8).await?;
        charge.recharge = next;
        self.profile = Some(charge);
        Ok(())
    }
    /// An interrupted forced recharge still needs a verified inhibit
    /// or the remainder of its minimum off time.
    pub const fn recharge_pending(&self) -> bool {
        self.restart.pending()
    }
    /// Restart a terminated cycle with the existing charging permission.
    /// Recheck the pack, input, limits and temperature before re-enabling.
    /// After cancellation drain the adapter. The next approved
    /// [`Controller::enable`] with `on = true` completes the hold even
    /// after stop and reconfiguration. Use the same monotonic clock.
    pub async fn force_recharge<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let p = self.exclusive()?.charger;
        self.termination.available()?;
        self.profile().ok_or(Invalid::Profile)?;
        let status = self.status(b, h).await?;
        if status.phase != Phase::Terminated {
            return Err(Invalid::State.into());
        }
        status.check()?;
        expect(b, h, p, CHG_ENABLE, 1, 1).await?;
        expect(b, h, p, CHG_PAUSE, 1, 0).await?;
        self.restart.request();
        self.enable(b, h, true).await
    }
}
