//! Long-duration battery temperature protection.
//!
//! linux: google_charger.c bd_update_stats, chg_bd_can_reset,
//! bd_check_timer_pause and bd_recharge_logic.
//! The independent instantaneous temperature cutoff still applies.
use crate::{Intent, Invalid, Reading, Request, Result};
use core::time::Duration;
use hw::{Instant, time::s};

/// Hysteresis while temperature protection is active.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recharge {
    /// Displayed battery capacity, in whole percent.
    Capacity {
        /// Permit recharge at or below this level.
        lower: u8,
        /// Stop again at or above this level.
        upper: u8,
    },
    /// Use averaged voltage, with the trigger voltage as upper bound.
    Voltage {
        /// Permit recharge at or below this voltage.
        lower_uv: u32,
    },
}

/// Protection worker cadences. The pack-specific exposure and recovery
/// times are part of the activation and resume conditions.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Discard a partial exposure after a longer disconnect.
    pub reset: Duration,
    /// Recheck the pack while triggered and disconnected.
    pub check: Duration,
}
impl Timeouts {
    /// CHG_WORK_BD_RESET_INT_SEC and CHG_WORK_BD_TRIGGERED_MS.
    pub const LINUX: Self = Self {
        reset: s(300),
        check: s(300),
    };
}

/// Time and temperature required to resume after unplugging.
#[derive(Debug, Clone, Copy)]
pub struct Recovery {
    /// Minimum time disconnected. The comparison is strict.
    pub unplugged: Duration,
    /// Highest temperature at which the delay suffices.
    pub max_mc: i32,
}

/// Independent pack limits. Temperatures are in millidegrees Celsius.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Minimum average voltage for exposure accounting before activation.
    /// Zero uses no voltage threshold in capacity mode.
    pub trigger_uv: u32,
    /// Minimum temperature for exposure accounting.
    pub trigger_mc: i32,
    /// Time required at elevated temperature.
    pub exposure: Duration,
    /// Recharge hysteresis.
    pub recharge: Recharge,
    /// Resume immediately below this percentage. Zero disables this check.
    pub resume_percent: u8,
    /// Resume at or below this temperature, even while connected.
    pub resume_mc: Option<i32>,
    /// Optional recovery rule while disconnected.
    pub recovery: Option<Recovery>,
    /// Limit on subsequent recharges between the lower and upper bounds.
    pub recharge_ua: u32,
    /// Worker intervals.
    pub timeouts: Timeouts,
}

/// Additional data from the same observation as the charge request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// Battery voltage averaged by the gauge.
    pub average_uv: u32,
    /// Displayed capacity, including any smoothing.
    pub percent: u8,
    /// Adaptive charging or a charge limit is deliberately holding off
    /// the charger. A high raw state of charge overrides this pause.
    pub paused: bool,
}

/// Reason a latched limit was released or a partial exposure was cleared.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resume {
    /// Low battery.
    Capacity,
    /// Absolute temperature threshold.
    Cool,
    /// Sufficient time and cooling after disconnection.
    Unplugged,
    /// Partial exposure discarded on reconnection.
    Timeout,
}

/// Restrictions after applying an observation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Decision {
    /// Accumulated hot time to report to the battery owner.
    pub exposure: Duration,
    /// Temperature protection is active.
    pub triggered: bool,
    /// Additional ceiling already applied to both inputs. Zero means hold.
    pub limit_ua: Option<u32>,
    /// Ask the power owner to suspend input so the battery can discharge.
    /// This requires platform action in addition to disabling charge.
    pub suspend_input: bool,
    /// A recovery event for the owner of the battery status.
    pub resume: Option<Resume>,
    /// Recheck after disconnect, even if no charging worker is running.
    pub next: Option<Instant>,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Observation {
    reading: Reading,
    status: Status,
    online: bool,
}

/// State of one battery, retained across input changes and suspend.
#[derive(Debug)]
pub struct Defender {
    cfg: Config,
    last: Option<(Observation, Decision)>,
    offline: Option<Instant>,
    counted: Option<Instant>,
    hot: Duration,
    triggered: bool,
    recharging: bool,
    complete: bool,
}

impl Config {
    fn valid(self) -> bool {
        let thresholds = match self.recharge {
            Recharge::Capacity { lower, upper } => lower > 0 && lower < upper && upper <= 100,
            Recharge::Voltage { lower_uv } => lower_uv > 0 && lower_uv < self.trigger_uv,
        };
        thresholds
            && self.resume_percent <= 100
            && self.recharge_ua != 0
            && self.resume_mc.is_none_or(|v| v < self.trigger_mc)
            && self
                .recovery
                .is_none_or(|r| r.max_mc < self.trigger_mc && !r.unplugged.is_zero())
            && (self.resume_percent != 0 || self.resume_mc.is_some() || self.recovery.is_some())
    }
}

impl Defender {
    /// Start with a fresh pack. Do not reinitialize at each cable event.
    pub fn new(cfg: Config) -> Result<Self> {
        if !cfg.valid() {
            return Err(Invalid::Profile.into());
        }
        if cfg.exposure.is_zero() || cfg.timeouts.reset.is_zero() || cfg.timeouts.check.is_zero() {
            return Err(Invalid::Intervals.into());
        }
        Ok(Self {
            cfg,
            last: None,
            offline: None,
            counted: None,
            hot: Duration::ZERO,
            triggered: false,
            recharging: false,
            complete: false,
        })
    }

    /// Time accumulated across charging sessions.
    pub const fn exposure(&self) -> Duration {
        self.hot
    }
    /// Whether the long-duration rule is active.
    pub const fn triggered(&self) -> bool {
        self.triggered
    }

    /// Restrict both source goals after applying pack and source limits.
    /// On a pause, retain an approved input until discharge is required.
    /// A release request or earlier inhibition takes priority. Call once
    /// with a fresh sample at disconnect (both goals absent), then by the
    /// returned deadline. Replaying the same observation is idempotent.
    /// Inconsistent or missing data inhibits charging and is not counted.
    pub fn apply(&mut self, r: &mut Request, status: Status) -> Result<Decision> {
        let online = r.usb.is_some() || r.wireless.is_some();
        let decision = r
            .reading
            .ok_or(Invalid::Request.into())
            .and_then(|reading| {
                self.observe(Observation {
                    reading,
                    status,
                    online,
                })
            });
        let limit = match decision {
            Ok(d) => d.limit_ua,
            Err(_) => Some(0),
        };
        if limit == Some(0) && r.intent != Intent::Release {
            let enabled = r.usb.or(r.wireless).is_some_and(|g| g.charge_ua != 0);
            r.intent = if (enabled || r.intent == Intent::Hold)
                && decision.is_ok_and(|d| !d.suspend_input)
            {
                Intent::Hold
            } else {
                Intent::Charge
            };
        }
        if let Some(ua) = limit {
            for goal in [&mut r.usb, &mut r.wireless].into_iter().flatten() {
                goal.charge_ua = goal.charge_ua.min(ua);
            }
        }
        decision
    }

    fn observe(&mut self, o: Observation) -> Result<Decision> {
        let now = o.reading.at;
        if o.status.percent > 100 || o.status.average_uv == 0 || o.reading.pack.voltage_uv == 0 {
            return Err(Invalid::Request.into());
        }
        if let Some((previous, decision)) = self.last {
            if previous == o {
                return Ok(decision);
            }
            if previous.reading.at > now
                || (previous.reading.at == now && previous.online == o.online)
            {
                return Err(Invalid::Request.into());
            }
        }
        let reconnect = o.online && self.offline.is_some();
        if !o.online && self.offline.is_none() {
            self.offline = Some(now);
            self.complete = false;
        }
        let why = self.can_resume(o);
        let mut resume = None;
        if reconnect && !self.triggered && why.is_some() {
            self.clear();
            resume = why;
        }
        if o.online {
            self.offline = None;
        }
        if self.triggered || (o.online && o.status.average_uv >= self.cfg.trigger_uv) {
            let pack = o.reading.pack;
            let pause = o.status.paused && pack.soc() < 9500;
            let since = self.counted.replace(now).unwrap_or(now);
            if pack.temperature_mc >= self.cfg.trigger_mc && !pause {
                self.hot = self.hot.saturating_add(now.since(since));
            }
            // Only hot intervals are admitted, so their weighted mean
            // is always at least the trigger temperature.
            if !self.triggered {
                self.triggered = self.hot >= self.cfg.exposure;
            } else if why.is_some() {
                self.clear();
                resume = why;
            }
        }
        let (limit_ua, suspend_input) = if self.triggered && o.online {
            self.recharge(o.status)
        } else {
            (None, false)
        };
        let next = (!o.online && self.triggered).then(|| now + self.cfg.timeouts.check);
        let decision = Decision {
            exposure: self.hot,
            triggered: self.triggered,
            limit_ua,
            suspend_input,
            resume,
            next,
        };
        self.last = Some((o, decision));
        Ok(decision)
    }

    fn can_resume(&self, o: Observation) -> Option<Resume> {
        let temp = o.reading.pack.temperature_mc;
        if o.status.percent < self.cfg.resume_percent {
            return Some(Resume::Capacity);
        }
        if self.cfg.resume_mc.is_some_and(|t| temp <= t) {
            return Some(Resume::Cool);
        }
        let elapsed = o.reading.at.since(self.offline?);
        if o.online && !self.triggered && elapsed > self.cfg.timeouts.reset {
            return Some(Resume::Timeout);
        }
        if (!o.online || !self.triggered)
            && self
                .cfg
                .recovery
                .is_some_and(|r| temp <= r.max_mc && elapsed > r.unplugged)
        {
            return Some(Resume::Unplugged);
        }
        None
    }

    fn clear(&mut self) {
        self.triggered = false;
        self.counted = None;
        self.hot = Duration::ZERO;
    }

    fn recharge(&mut self, s: Status) -> (Option<u32>, bool) {
        let (value, lower, upper) = match self.cfg.recharge {
            Recharge::Capacity { lower, upper } => {
                (u32::from(s.percent), u32::from(lower), u32::from(upper))
            }
            Recharge::Voltage { lower_uv } => (s.average_uv, lower_uv, self.cfg.trigger_uv),
        };
        if self.recharging && value >= upper {
            self.recharging = false;
            self.complete = true;
        } else if value <= lower {
            self.recharging = true;
        }
        if !self.recharging {
            return (Some(0), value > upper);
        }
        let capped = self.complete && value >= lower;
        (capped.then_some(self.cfg.recharge_ua), false)
    }
}

#[cfg(kani)]
mod proofs {
    use super::{Config, Defender, Recharge, Status, Timeouts, s};
    #[kani::proof]
    fn recharge_bounds() {
        let lower: u8 = kani::any();
        let upper: u8 = kani::any();
        let percent: u8 = kani::any();
        let previous: bool = kani::any();
        let cfg = Config {
            trigger_uv: 0,
            trigger_mc: 35_000,
            exposure: s(30),
            recharge: Recharge::Capacity { lower, upper },
            resume_percent: 25,
            resume_mc: None,
            recovery: None,
            recharge_ua: 200_000,
            timeouts: Timeouts::LINUX,
        };
        if let Ok(mut d) = Defender::new(cfg) {
            assert!(lower < upper && upper <= 100);
            d.recharging = previous;
            d.complete = kani::any();
            let status = Status {
                average_uv: 4_000_000,
                percent,
                paused: false,
            };
            let (limit, suspend) = d.recharge(status);
            let allowed = percent <= lower || previous && percent < upper;
            assert_eq!(limit == Some(0), !allowed);
            assert_eq!(suspend, percent > upper);
            assert_eq!(d.recharging, allowed);
            assert_eq!(d.recharge(status), (limit, suspend));
        }
    }
}
