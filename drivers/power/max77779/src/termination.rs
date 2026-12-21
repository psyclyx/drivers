//! Charge completion and power-supply notifications.
//! linux: max77779_chgr_irq, max77779_is_full, max77779_get_status
//! and max77779_enable_sw_recharge in max77779_charger.c.
//!
//! Keep a [`Completion`] for one pack and one charger. Pass a fresh
//! gauge voltage when handling DONE or TOP_OFF. A change to either
//! input takes precedence over DONE. The host owns reconnect policy,
//! pack thresholds and the decision to request another charge cycle.
use crate::{
    Charger, Error, Fault, Invalid, Limits, Result,
    charger::{BUCK, CHARGE, ChargeState, MODE, Phase, Status},
    irq::{Causes, Pending},
};
use hw::{Diag, Sleep, lifecycle::enter};
use i2c::I2c;

/// Power-supply notifications from the internal charger handler.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use]
pub struct Changes {
    /// Refresh the CHGIN source and check whether WCIN limiting should pause.
    pub wired: bool,
    /// Refresh the WCIN source.
    pub wireless: bool,
    /// Refresh the primary charger.
    pub charger: bool,
    /// TOP_OFF before reaching the qualified termination voltage.
    pub early_topoff: bool,
}

/// Voltage-qualified DONE latch. Neither polling a DONE phase alone
/// nor an unrelated interrupt can assert it.
#[derive(Debug)]
pub struct Completion {
    target_mv: u16,
    debounce_mv: u16,
    done: bool,
}
impl Completion {
    /// A zero termination threshold disables full reporting.
    pub const fn new(target_mv: u16, debounce_mv: u16) -> Result<Self> {
        if target_mv != 0 && debounce_mv >= target_mv {
            return Err(Error::Invalid(Invalid::Limits));
        }
        Ok(Self {
            target_mv,
            debounce_mv,
            done: false,
        })
    }
    /// linux: CHG_TERM_VOLT_DEBOUNCE, in millivolts.
    pub const fn linux(target_mv: u16) -> Result<Self> {
        Self::new(target_mv, 200)
    }
    /// Confirmed DONE event retained across small voltage drops.
    pub const fn latched(&self) -> bool {
        self.done
    }
    /// Forget the previous pack or session on replacement, reset or loss.
    pub fn reset(&mut self) {
        self.done = false;
    }
    fn qualified(&self, uv: Option<u32>) -> bool {
        let threshold = if self.done {
            self.target_mv.saturating_sub(self.debounce_mv)
        } else {
            self.target_mv
        };
        threshold != 0 && uv.is_some_and(|v| v / 1000 >= u32::from(threshold))
    }
    /// Consume only the internal bits of one routed snapshot. Supply
    /// [`crate::Sample::voltage`] in microvolts or `None` on a missed
    /// sample. The caller acknowledges the processed bits separately.
    pub fn on_irq(&mut self, pending: Pending, uv: Option<u32>) -> Changes {
        let active = pending.internal;
        let wired = active.intersects(Causes::CHGIN);
        let wireless = active.intersects(Causes::WCIN);
        let qualified = self.qualified(uv);
        if wired || wireless {
            self.reset();
        } else if active.intersects(Causes::DONE) && qualified {
            self.done = true;
        }
        Changes {
            wired,
            wireless,
            charger: wired || wireless || active.intersects(Causes::BAT.with(Causes::DONE)),
            early_topoff: active.intersects(Causes::TOP_OFF) && !qualified,
        }
    }
    /// Report full only for an online DONE phase with the latch set.
    /// A low or unavailable voltage during DONE releases the latch.
    pub fn full(&mut self, status: Status, uv: Option<u32>) -> bool {
        if !(status.wired || status.wireless) || status.phase != Phase::Done {
            return false;
        }
        self.done &= self.qualified(uv);
        self.done
    }
}

impl Charger {
    /// Explicit software recharge on a configured buck. Return `false`
    /// without modifying the mode if neither the latch nor hardware
    /// reports DONE. A disabled buck charge path remains disabled.
    /// On error or cancellation during programming, stop, reset the
    /// latch and reconfigure before trying another charge cycle.
    pub async fn recharge<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        completion: &mut Completion,
    ) -> Result<bool> {
        let mode = match self.state {
            ChargeState::Ready => BUCK,
            ChargeState::Charging => CHARGE,
            _ => return Err(Invalid::State.into()),
        };
        let limits = self.limits.ok_or(Invalid::State)?;
        if !self.restart_needed(b, h, completion).await? {
            return Ok(false);
        }
        self.restart_buck(b, h, mode, limits, completion).await?;
        Ok(true)
    }
    pub(crate) async fn restart_needed<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        completion: &Completion,
    ) -> Result<bool> {
        Ok(completion.latched() || self.status(b, h).await?.phase == Phase::Done)
    }
    pub(crate) async fn restart_buck<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: u8,
        limits: Limits,
        completion: &mut Completion,
    ) -> Result<()> {
        let saved = self.mode(b, h).await?;
        if saved & 15 != mode {
            return Err(Fault::Mismatch(MODE).into());
        }
        if !self.status(b, h).await?.ready(Some(limits.input)) {
            return Err(Fault::Source.into());
        }
        let previous = self.state;
        enter(h, &mut self.state, ChargeState::Programming);
        let result = async {
            self.checked(b, h, MODE, 15, 0).await?;
            // Revalidate the selected input, protection and limits before
            // restoring any load. Never resume a changed or unknown mode.
            self.verify(b, h, limits.fields().ok_or(Invalid::Limits)?)
                .await?;
            if mode == CHARGE {
                self.check_current(b, h, limits.charge_ua).await?;
            }
            if !self.status(b, h).await?.ready(Some(limits.input)) {
                return Err(Fault::Source.into());
            }
            if self.mode(b, h).await? != saved & !15 {
                return Err(Fault::Mismatch(MODE).into());
            }
            self.checked(b, h, MODE, 15, mode).await?;
            completion.reset();
            Ok(())
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                previous
            } else {
                ChargeState::Failed
            },
        );
        result
    }
}
