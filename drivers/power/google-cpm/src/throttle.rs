//! Thermal votes, COP warnings and taper timers.
//! linux: gcpm_update_mdis_charge_cntl_limit, gcpm_taper_step,
//! gcpm_cop_warn_work and google_cpm_cop_warn_irq_handler.
use crate::{
    Goal, Result,
    limits::{alarm, duration},
};
use charger::Pack;
use core::time::Duration;
use hw::{Instant, time::s};

/// Output of one thermal state for one input. Zero on the relevant
/// output forbids selecting that path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ceiling {
    /// Battery current at the primary charger.
    pub buck_ua: u32,
    /// Battery current with the direct converter active.
    pub direct_ua: u32,
    /// Input current at the supply, for either path.
    pub input_ua: u32,
}
impl Ceiling {
    /// No thermal request. Other ceilings always apply.
    pub const OPEN: Self = Self {
        buck_ua: u32::MAX,
        direct_ua: u32::MAX,
        input_ua: u32::MAX,
    };
    /// Critical cooling demand.
    pub const OFF: Self = Self {
        buck_ua: 0,
        direct_ua: 0,
        input_ua: 0,
    };
    pub(crate) const fn blocked(self) -> bool {
        self.input_ua == 0 || self.buck_ua == 0 && self.direct_ua == 0
    }
}
/// A row of the host's multi-output mitigation table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Level {
    /// USB source limits.
    pub usb: Ceiling,
    /// Wireless source limits.
    pub wireless: Ceiling,
}
/// Back off battery current after a burst of warnings and release it
/// after a quiet window. A hard fault always calls for immediate cutoff.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Backoff {
    /// Count of warning edges required in one window.
    pub trigger: u32,
    /// Derate per qualified window in microamps.
    pub step_ua: u32,
    /// Time from the first warning to assessment.
    pub window: Duration,
}
impl Backoff {
    /// linux: COP_WARN_BACKOFF_MS, COP_WARN_DEFAULT_TRIGGER_COUNT and
    /// COP_WARN_DEFAULT_OFFSET_MA converted to microamps.
    pub const LINUX: Self = Self {
        trigger: 3,
        step_ua: 100_000,
        window: s(9),
    };
    pub(crate) const fn valid(self) -> bool {
        self.trigger > 0 && self.step_ua > 0 && duration(self.window)
    }
}
#[derive(Default)]
pub(crate) struct Warnings {
    pub next: Option<Instant>,
    count: u32,
    pub offset: u32,
}
impl Warnings {
    pub(crate) fn advance(&mut self, now: Instant, rule: Backoff) -> Result<()> {
        if self.next.is_some_and(|due| due <= now) {
            if self.count >= rule.trigger {
                self.next = Some(alarm(now, rule.window)?);
                self.offset = self.offset.saturating_add(rule.step_ua);
            } else {
                self.next = None;
                self.offset = 0;
            }
            self.count = 0;
        }
        Ok(())
    }
    pub(crate) fn record(&mut self, now: Instant, edges: u32, rule: Backoff) -> Result<()> {
        self.advance(now, rule)?;
        if edges > 0 {
            if self.next.is_none() {
                self.next = Some(alarm(now, rule.window)?);
            }
            self.count = self.count.saturating_add(edges);
        }
        Ok(())
    }
}
/// Optional qualified handback to the main charger. Current cannot
/// fall below half the original taper target due to taper alone.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Taper {
    /// Voltage qualification for each decrement.
    pub min_uv: u32,
    /// Maximum charging current for each decrement.
    pub max_ua: u32,
    /// Qualified intervals to skip before stepping.
    pub grace: u16,
    /// Number of derating steps before handback.
    pub steps: u16,
    /// Current reduction per step at the battery.
    pub step_ua: u32,
    /// Float voltage reduction while tapering.
    pub margin_uv: u32,
    /// Minimum time between steps.
    pub interval: Duration,
}
impl Taper {
    pub(crate) const fn valid(self) -> bool {
        duration(self.interval) && self.steps > 0
    }
    /// Calculate one host target. A zero step preserves normal demand.
    pub const fn apply(self, mut g: Goal, step: u16) -> Goal {
        if step != 0 {
            let current = g
                .charge_ua
                .saturating_sub(self.step_ua.saturating_mul(step as u32));
            let half = g.charge_ua.div_ceil(2);
            g.charge_ua = if current > half { current } else { half };
            g.float_uv = g.float_uv.saturating_sub(self.margin_uv);
        }
        g
    }
}
#[derive(Default)]
pub(crate) struct Countdown {
    pub next: Option<Instant>,
    grace: u16,
    step: u16,
}
impl Countdown {
    pub(crate) fn sample(
        &mut self,
        now: Instant,
        rule: Taper,
        pack: Pack,
        goal: Goal,
    ) -> Result<Option<Goal>> {
        if self.next.is_none_or(|due| now >= due) {
            if self.step >= rule.steps {
                self.next = None;
                return Ok(None);
            }
            self.next = Some(alarm(now, rule.interval)?);
            if pack.voltage_uv >= rule.min_uv
                && pack.current_ua >= 0
                && pack.current_ua <= i64::from(rule.max_ua)
            {
                if self.grace < rule.grace {
                    self.grace += 1;
                } else {
                    self.step += 1;
                }
            }
        }
        Ok(Some(rule.apply(goal, self.step)))
    }
}
