//! PMIC5 state-of-charge reporting.
//!
//! Feed each new system estimate to [`Tracker::observe`] once. Pass the
//! freshest power state to [`Tracker::poll`] on power changes and alarms.
//! Display [`Report::percent`], write [`Report::monotonic`] with
//! [`Controller::set_soc`](crate::Controller::set_soc), and use the raw
//! pack measurements for charge control. Retrying a write uses the same
//! report. Discard the tracker on battery removal or profile replacement.
//!
//! linux: qg-soc.c and qpnp-qg.c (qg_charge_full_update).
use crate::{Invalid, Result, Sample};
use core::time::Duration;
use hw::{Instant, time::s};
mod adjust;

/// Charger status. An attached source can be offline or inhibited.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// Charger idle or inhibited.
    Idle,
    /// Supplying the load from the battery.
    Discharging,
    /// Actively charging.
    Charging,
    /// Full with input power.
    Full,
}

/// Battery conditions used by taper scaling and the full latch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Health {
    /// Normal operation.
    Good,
    /// Cool or warm band with reduced charge current.
    Derated,
    /// Other health status.
    Other,
}

/// One charger observation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Power {
    /// Input is physically present.
    pub connected: bool,
    /// Charger state.
    pub status: Status,
    /// Charging has terminated.
    pub done: bool,
    /// Input current is constrained.
    pub limited: bool,
    /// Battery health.
    pub health: Health,
}
impl Power {
    /// Healthy pack with no external supply.
    pub const UNPLUGGED: Self = Self {
        connected: false,
        status: Status::Idle,
        done: false,
        limited: false,
        health: Health::Good,
    };
    fn can_rise(self) -> bool {
        self.connected && matches!(self.status, Status::Charging | Status::Full)
    }
}

/// Snapshot for an estimate, power change or timer event.
#[derive(Debug, Clone, Copy)]
pub struct Context {
    /// Monotonic time including sleep.
    pub now: Instant,
    /// Power and battery status.
    pub power: Power,
    /// Measured temperature, if available.
    pub temperature_mc: Option<i32>,
    /// Time until the next complete FIFO, capped at 64 seconds.
    pub fifo_left: Duration,
}

/// One qualified estimate with the last complete QG sample.
#[derive(Debug, Clone, Copy)]
pub struct Estimate {
    /// Usable charge in basis points of full (0 through 10,000).
    pub system_bp: u16,
    /// Raw battery charge in basis points for discharge correction.
    pub battery_bp: Option<u16>,
    /// Latest FIFO reading. Positive current means discharge.
    pub sample: Sample,
    /// Hardware average voltage for the empty threshold check.
    pub average_uv: Option<u32>,
}

/// Final voltage scaling during discharge.
#[derive(Debug, Clone, Copy)]
pub struct Voltage {
    /// Upper boundary for voltage scaling.
    pub entry_uv: u32,
    /// Blend voltage with remaining usable charge. The Linux default is false.
    pub blend: bool,
}

/// Current taper near termination.
#[derive(Debug, Clone, Copy)]
pub struct Taper {
    /// Minimum system estimate in basis points.
    pub entry_bp: u16,
    /// Positive magnitude of the termination current.
    pub termination_ua: u32,
}

/// Full indication after charging terminates.
#[derive(Debug, Clone, Copy)]
pub struct Hold {
    /// Percentage at which the charger resumes.
    pub recharge: u8,
    /// Delay the drop from 100 percent on unplug or recharge.
    pub linearize: bool,
    /// Report the recharge workaround for applicable PMIC revisions.
    pub request_recharge: bool,
}

/// Minimum delay between displayed percentage steps.
#[derive(Debug, Clone, Copy)]
pub struct Intervals {
    /// Ordinary scaling.
    pub normal: Duration,
    /// Cold pack.
    pub cold: Duration,
    /// Final voltage scaling.
    pub low: Duration,
    /// Delay at and above the recharge threshold after leaving full.
    pub maintenance: Duration,
}
impl Intervals {
    /// Defaults from qg-soc.c.
    pub const LINUX: Self = Self {
        normal: s(20),
        cold: s(4),
        low: s(10),
        maintenance: s(120),
    };
}

/// Reporting policy from the battery profile and QG configuration.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Discharge cutoff.
    pub cutoff_uv: u32,
    /// Minimum percentage change per step.
    pub step: u8,
    /// Apply the cold interval below this temperature.
    pub cold_mc: i32,
    /// Optional final voltage scaling.
    pub voltage: Option<Voltage>,
    /// Optional taper scaling.
    pub taper: Option<Taper>,
    /// Follow raw charge loss when the system estimate is ahead.
    pub discharge: bool,
    /// Optional full-charge latch.
    pub hold: Option<Hold>,
    /// Scaling cadence.
    pub intervals: Intervals,
}
impl Config {
    /// One-percent steps and no optional scaling.
    pub const fn new(cutoff_uv: u32) -> Self {
        Self {
            cutoff_uv,
            step: 1,
            cold_mc: 0,
            voltage: None,
            taper: None,
            discharge: false,
            hold: None,
            intervals: Intervals::LINUX,
        }
    }
    fn validate(self) -> Result<()> {
        if self.cutoff_uv == 0
            || self.cutoff_uv.checked_add(50_000).is_none()
            || self.voltage.is_some_and(|v| v.entry_uv <= self.cutoff_uv)
        {
            return Err(Invalid::Voltage.into());
        }
        if !(1..=100).contains(&self.step)
            || self.taper.is_some_and(|t| {
                t.entry_bp > 10_000 || t.termination_ua == 0 || t.termination_ua > i32::MAX as u32
            })
            || self.hold.is_some_and(|h| h.recharge >= 100)
        {
            return Err(Invalid::Soc.into());
        }
        let i = self.intervals;
        if [i.normal, i.cold, i.low, i.maintenance]
            .iter()
            .any(Duration::is_zero)
        {
            return Err(Invalid::Sampling.into());
        }
        Ok(())
    }
}

/// Current outputs. Alarm deadlines are absolute and include time asleep.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Report {
    /// Adjusted target in percent.
    pub target: u8,
    /// Stepped value for the hardware SOC register.
    pub monotonic: u8,
    /// State of charge for the user, including the optional full hold.
    pub percent: u8,
    /// Next time to poll if no new estimate or supply event arrives.
    pub next: Option<Instant>,
    /// The charger may need the PMIC recharge workaround. The host
    /// decides whether to request it and checks charging eligibility.
    pub recharge: bool,
}

/// A single pack's adjustment state, full latch and alarm.
#[derive(Debug, Clone)]
pub struct Tracker {
    cfg: Config,
    adjust: adjust::Adjust,
    target: u8,
    monotonic: u8,
    full: bool,
    maintenance: Option<(u8, Instant)>,
    last: Instant,
    period: Duration,
    next: Option<Instant>,
}

impl Tracker {
    /// Seed from a qualified boot or shutdown percentage.
    pub fn new(cfg: Config, percent: u8) -> Result<Self> {
        cfg.validate()?;
        if percent > 100 {
            return Err(Invalid::Soc.into());
        }
        Ok(Self {
            cfg,
            adjust: adjust::Adjust::new(percent),
            target: percent,
            monotonic: percent,
            full: false,
            maintenance: None,
            last: Instant::ZERO,
            period: Duration::ZERO,
            next: None,
        })
    }

    /// Consume one fresh estimate and perform at most one percentage step.
    pub fn observe(&mut self, ctx: Context, e: Estimate) -> Result<Report> {
        if e.system_bp > 10_000 || e.battery_bp.is_some_and(|n| n > 10_000) {
            return Err(Invalid::Soc.into());
        }
        self.check(ctx)?;
        self.target = self.adjust.target(&self.cfg, self.monotonic, ctx.power, e);
        Ok(self.service(ctx, true))
    }

    /// Handle a supply change or timer without counting another FIFO
    /// reading. An early poll never advances a pending timer.
    pub fn poll(&mut self, ctx: Context) -> Result<Report> {
        self.check(ctx)?;
        Ok(self.service(ctx, false))
    }

    fn check(&self, ctx: Context) -> Result<()> {
        if ctx.now < self.last {
            return Err(Invalid::State.into());
        }
        Ok(())
    }

    fn latch(&mut self, ctx: Context) -> bool {
        let Some(hold) = self.cfg.hold else {
            return false;
        };
        let p = ctx.power;
        if !self.full {
            if p.done && self.monotonic >= 99 && p.health == Health::Good {
                self.full = true;
                self.maintenance = None;
            }
            return false;
        }
        let request = hold.request_recharge
            && p.connected
            && p.status != Status::Charging
            && self.monotonic <= hold.recharge;
        if !p.done && (!p.connected || self.monotonic < hold.recharge) {
            self.full = false;
            if hold.linearize && self.monotonic < 100 {
                self.maintenance = Some((100, ctx.now + self.cfg.intervals.maintenance));
            }
        }
        request
    }

    fn pending(&self, p: Power) -> bool {
        self.maintenance.is_some_and(|(v, _)| v > self.monotonic)
            || needs_step(self.monotonic, self.target, self.cfg.step, p.can_rise())
    }

    fn advance(&mut self, ctx: Context) {
        let p = ctx.power;
        if needs_step(self.monotonic, self.target, self.cfg.step, p.can_rise()) {
            self.monotonic = step(self.monotonic, self.target, self.cfg.step);
        }
        if let Some((v, deadline)) = self.maintenance {
            let (next, when) =
                if ctx.now >= deadline || self.cfg.hold.is_some_and(|h| v < h.recharge) {
                    (
                        v.saturating_sub(self.cfg.step),
                        ctx.now + self.cfg.intervals.maintenance,
                    )
                } else {
                    (v, deadline)
                };
            self.maintenance = (next > self.monotonic).then_some((next, when));
        }
    }

    fn interval(&self, ctx: Context) -> Duration {
        let i = self.cfg.intervals;
        let minimum = if ctx.temperature_mc.is_some_and(|t| t < self.cfg.cold_mc) {
            i.cold
        } else if let (Some((v, _)), Some(h)) = (self.maintenance, self.cfg.hold)
            && v >= h.recharge
        {
            i.maintenance
        } else if self.adjust.low() {
            i.low
        } else {
            i.normal
        };
        let distance = self.monotonic.abs_diff(self.target).max(
            self.maintenance
                .map_or(0, |(v, _)| v.abs_diff(self.monotonic)),
        );
        let steps = distance / self.cfg.step;
        let left = ctx.fifo_left.as_millis().min(64_000) as u64;
        let slice = left / (u64::from(steps) + 1);
        minimum.max(Duration::from_millis(slice.saturating_sub(2000)))
    }

    fn service(&mut self, ctx: Context, fresh: bool) -> Report {
        self.last = ctx.now;
        let due = fresh || self.next.is_none_or(|when| when <= ctx.now);
        if due && self.pending(ctx.power) {
            self.advance(ctx);
        }
        // Qualify the hold and recharge request against this report's
        // hardware percentage, including any step taken at the alarm.
        let recharge = self.latch(ctx);
        if !self.pending(ctx.power) {
            self.next = None;
        } else if due {
            if fresh || self.next.is_none() {
                self.period = self.interval(ctx);
            }
            let deadline = ctx.now + self.period;
            self.next = (deadline > ctx.now).then_some(deadline);
        }
        let percent = if self.full {
            100
        } else {
            self.maintenance.map_or(self.monotonic, |(v, _)| v)
        };
        Report {
            target: self.target,
            monotonic: self.monotonic,
            percent,
            next: self.next,
            recharge,
        }
    }
}

const fn needs_step(current: u8, target: u8, delta: u8, can_rise: bool) -> bool {
    (target < current || (target > current && can_rise))
        && (target == 0 || target == 100 || current.abs_diff(target) >= delta)
}

// A non-dividing step can take a shorter final step at the endpoints.
const fn step(current: u8, target: u8, delta: u8) -> u8 {
    let gap = current.abs_diff(target);
    if gap <= delta {
        target
    } else if target < current {
        current - delta
    } else {
        current + delta
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn full_boundary() {
        let bp: u16 = kani::any();
        let prev: u8 = kani::any();
        kani::assume(bp <= 10_000 && prev <= 100);
        let target = adjust::round(bp, prev);
        assert!(target <= 100);
        assert_eq!(target == 100, bp == 10_000 || bp >= 9_900 && prev == 100);
        assert!(bp.abs_diff(u16::from(target) * 100) <= 100);
    }

    #[kani::proof]
    fn monotonic_step() {
        let (from, to, delta, can_rise): (u8, u8, u8, bool) = kani::any();
        kani::assume(from <= 100 && to <= 100 && delta != 0 && delta <= 100);
        if needs_step(from, to, delta, can_rise) {
            let next = step(from, to, delta);
            assert!(next <= 100 && next.abs_diff(from) <= delta);
            assert!(next.abs_diff(to) < from.abs_diff(to));
            assert!(next < from || can_rise);
        } else if to == 0 || to == 100 && can_rise {
            assert_eq!(from, to);
        }
    }
}
