//! External boost overvoltage handling.
//!
//! linux: check_and_clear_ext_bst, process_power_status,
//! ext_bst_ovp_clear_work and max77759_process_vsafe0v.
//!
//! When the comparator fires the ADC may still report the old voltage.
//! Drain [`Controller::take_irq`] both on the level interrupt and at the
//! returned [`State::Recheck`] deadline. Check [`Controller::boost_state`]
//! even when ALERT is zero. A trip turns off the external output. Withdraw
//! all upstream source votes, stop the associated route and handle the loss
//! of VBUS before calling [`Controller::rearm_boost`].
use crate::{
    Controller, Error, Fault, Invalid, Result,
    regs::{EXTENDED_STATUS, POWER_STATUS, SRC_HI_VOLT, VENDOR_EXTBST_CTRL},
};
use core::time::Duration;
use hw::{
    Diag, Sleep,
    time::{Instant, ms},
};
use i2c::I2c;

/// Optional monitor for a port using EXT_BST_EN as its source switch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Clear the external output when the measured voltage in mV is
    /// strictly greater than this limit and SRC_HI_VOLT is asserted.
    pub clear_mv: u16,
    /// Time allowed for a lagging ADC before one further sample.
    pub recheck: Duration,
}
impl Config {
    /// linux: ext-bst-ovp-clear-mv and EXT_BST_OVP_CLEAR_DELAY_MS.
    pub const fn linux(clear_mv: u16) -> Self {
        Self {
            clear_mv,
            recheck: ms(1000),
        }
    }
}

/// Protection state, independent of TCPCI packet handling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Waiting for the next comparator change.
    Armed,
    /// Sample again at this time, even in the absence of another alert.
    Recheck(Instant),
    /// Trip detected at the given mV. EXT_BST_EN still needs confirmation.
    /// Repair the bus and retry `take_irq` or `start`.
    Clearing(u16),
    /// Output confirmed off. The argument is the original trip voltage in mV.
    Tripped(u16),
}
impl State {
    /// Treat this source as lost until explicit rearming.
    pub const fn blocked(self) -> bool {
        matches!(self, Self::Clearing(_) | Self::Tripped(_))
    }
    pub(crate) fn sample(self, cfg: Config, now: Instant, high_mv: Option<u16>) -> Self {
        if self.blocked() {
            return self;
        }
        match high_mv {
            None => Self::Armed,
            Some(mv) if mv > cfg.clear_mv => Self::Clearing(mv),
            Some(_) => match self {
                Self::Recheck(at) if now >= at => Self::Armed,
                Self::Recheck(_) => self, // An IRQ storm must not defer the sample.
                _ => Self::Recheck(now.saturating_add(cfg.recheck)),
            },
        }
    }
}

pub(crate) struct Protection {
    cfg: Config,
    state: State,
}

impl Controller {
    /// Construct a controller with external boost monitoring. The
    /// threshold must allow a trip within the 10-bit ADC range.
    pub const fn with_boost_protection(cfg: crate::Config, monitor: Config) -> Result<Self> {
        if monitor.clear_mv == 0 || monitor.clear_mv >= 0x3ff * 25 || monitor.recheck.is_zero() {
            return Err(Error::Invalid(Invalid::Threshold));
        }
        let mut c = Self::new(cfg);
        c.protection = Some(Protection {
            cfg: monitor,
            state: State::Armed,
        });
        Ok(c)
    }

    /// `None` for a port without an external boost monitor.
    pub const fn boost_state(&self) -> Option<State> {
        match &self.protection {
            Some(p) => Some(p.state),
            None => None,
        }
    }

    pub(crate) fn can_source(&self) -> Result<()> {
        if self.boost_state().is_some_and(State::blocked) {
            return Err(Error::Invalid(Invalid::Sourcing));
        }
        Ok(())
    }

    pub(crate) async fn check_boost<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        let observed = self.read(b, h, VENDOR_EXTBST_CTRL).await?;
        if (observed & 1 != 0) != on {
            return Err(Error::Device(Fault::Boost(observed)));
        }
        Ok(())
    }

    pub(crate) async fn monitor_boost<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        alert: bool,
    ) -> Result<()> {
        let Some(p) = &self.protection else {
            return Ok(());
        };
        let state = p.state;
        let cfg = p.cfg;
        if !alert
            && !matches!(state, State::Clearing(_))
            && !matches!(state, State::Recheck(at) if h.now() >= at)
        {
            return Ok(());
        }
        let next = match state {
            State::Clearing(mv) | State::Tripped(mv) => State::Clearing(mv),
            _ => {
                // The external switch can source without a TCPCI command,
                // so SOURCING_VBUS alone cannot qualify the ADC.
                let high = self.read(b, h, POWER_STATUS).await? & SRC_HI_VOLT != 0
                    && self.read(b, h, VENDOR_EXTBST_CTRL).await? & 1 != 0;
                let sample = if high {
                    Some(self.vbus_mv(b, h).await?)
                } else {
                    None
                };
                state.sample(cfg, h.now(), sample)
            }
        };
        // Hold the inhibit across cancellation or a lost completion,
        // even if VBUS falls before the worker retries.
        self.set_boost_state(next);
        if let State::Clearing(mv) = next {
            self.update(b, h, VENDOR_EXTBST_CTRL, 1, 0).await?;
            self.check_boost(b, h, false).await?;
            self.set_boost_state(State::Tripped(mv));
        }
        Ok(())
    }

    fn set_boost_state(&mut self, state: State) {
        if let Some(p) = &mut self.protection {
            p.state = state;
        }
    }

    pub(crate) fn boost_off(&mut self) {
        if let Some(s) = self.boost_state() {
            self.set_boost_state(match s {
                State::Clearing(mv) | State::Tripped(mv) => State::Tripped(mv),
                _ => State::Armed,
            });
        }
    }

    /// Acknowledge a confirmed trip once all source votes have been
    /// removed. The switch stays off. Reject stale VSafe0V indications
    /// while POWER_STATUS still reports VBUS or an active source.
    pub async fn rearm_boost<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.active()?;
        if !matches!(self.boost_state(), Some(State::Tripped(_))) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.check_boost(b, h, false).await?;
        if self.read(b, h, POWER_STATUS).await? & (SRC_HI_VOLT | 0x14) != 0
            || self.read(b, h, EXTENDED_STATUS).await? & 1 == 0
        {
            return Err(Error::Invalid(Invalid::Powered));
        }
        self.set_boost_state(State::Armed);
        Ok(())
    }
}
