//! Remaining charge and discharge time for the QG normal profile.
//!
//! linux: fg-alg.c (ttf_work, get_time_to_full_locked, ttf_get_time_to_empty)
//! and qpnp-qg.c (qg_get_ttf_param, qg_get_power).
use crate::{
    Invalid, Record, Result, Sample,
    soc::{Power, Status},
};
use core::time::Duration;
use hw::{Instant, time::s};

/// Values for one reporting interval. The platform selects the capacity
/// for this pack, including any learned capacity feedback.
#[derive(Debug, Clone, Copy)]
pub struct Reading {
    /// Fresh sample with positive discharge current.
    pub sample: Sample,
    /// Reported integer percent.
    pub percent: u8,
    /// Effective full capacity in mAh.
    pub capacity_mah: u16,
    /// Pack resistance from the latest qualified reading.
    pub resistance_mohm: u16,
    /// Limiting charge voltage.
    pub float_uv: u32,
    /// Magnitude of termination current. Zero means unavailable.
    pub termination_ma: u16,
    /// Adaptive charging has reached the constant-voltage phase.
    pub adaptive: bool,
}
/// Current remaining time. The direction is part of the result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Remaining {
    /// Charging.
    Full(Duration),
    /// Discharging or idle.
    Empty(Duration),
}

/// Apply QG_FULL_SOC scaling after conversion from µAh to mAh.
pub const fn usable_mah(capacity_uah: u32, full_bp: u16) -> Option<u16> {
    if full_bp > 10_000 {
        return None;
    }
    let value = (capacity_uah as u64 / 1000) * full_bp as u64 / 10_000;
    report_mah(value)
}

const fn report_mah(value: u64) -> Option<u16> {
    if value == 0 || value > u16::MAX as u64 {
        None
    } else {
        Some(value as u16)
    }
}

impl Record {
    /// Estimate available power in µW at the minimum system voltage.
    /// Use DC pack resistance for average power or the measured ESR for
    /// a short pulse. Report zero when OCV cannot sustain the minimum.
    pub fn available_uw(&self, minimum_uv: u32, resistance_mohm: u32) -> Option<u64> {
        (u64::from(minimum_uv) * u64::from(self.ocv.saturating_sub(minimum_uv)))
            .checked_div(u64::from(resistance_mohm) * 1000)
    }
}

const N: usize = 10;
#[derive(Debug, Default, Clone)]
struct Median {
    values: [i64; N],
    head: usize,
    len: usize,
}
impl Median {
    fn add(&mut self, value: i64) -> i64 {
        self.values[self.head] = value;
        self.head = (self.head + 1) % N;
        self.len = (self.len + 1).min(N);
        let mut sorted = self.values;
        sorted[..self.len].sort_unstable();
        sorted[(self.len - 1) / 2].midpoint(sorted[self.len / 2])
    }
}

/// Two ten-sample medians and the last minute's charge-time estimate.
/// Keep one per pack and discard it on battery removal.
#[derive(Debug, Clone)]
pub struct Estimator {
    current: Median,
    voltage: Median,
    anchor: Option<(Instant, i64)>,
    connected: bool,
    due: Option<Instant>,
    report: Option<Remaining>,
    last: Instant,
}

impl Estimator {
    /// Start the input-settling interval. Use the same operation after
    /// invalidating the measurement history.
    pub fn new(now: Instant, connected: bool) -> Self {
        Self {
            current: Median::default(),
            voltage: Median::default(),
            connected,
            anchor: None,
            due: later(now, if connected { 35 } else { 5 }),
            report: None,
            last: now,
        }
    }
    /// Earliest time to sample. Power changes can be supplied sooner.
    pub const fn next(&self) -> Option<Instant> {
        self.due
    }

    /// Reset both windows when the supply changes. End sampling on
    /// termination and restart it when the charger leaves that state.
    pub fn power(&mut self, now: Instant, p: Power) -> Result<()> {
        if now < self.last {
            return Err(Invalid::State.into());
        }
        if p.connected != self.connected || (!p.done && self.due.is_none()) {
            *self = Self::new(now, p.connected);
        }
        if p.done {
            self.due = None;
            self.report = Some(Remaining::Full(Duration::ZERO));
        }
        self.last = now;
        Ok(())
    }

    /// Process at most one reading per interval. Returns the last report
    /// between samples and `None` during initial acquisition.
    pub fn sample(&mut self, now: Instant, p: Power, r: Reading) -> Result<Option<Remaining>> {
        if r.percent > 100 {
            return Err(Invalid::Soc.into());
        }
        if r.capacity_mah == 0 {
            return Err(Invalid::Capacity.into());
        }
        let charging = p.status == Status::Charging;
        if charging && r.float_uv == 0 {
            return Err(Invalid::Voltage.into());
        }
        self.power(now, p)?;
        if charging && r.percent == 100 {
            self.report = Some(Remaining::Full(Duration::ZERO));
            self.due = None;
            return Ok(self.report);
        }
        if self.due.is_none_or(|d| now < d) {
            return Ok(self.report);
        }
        let current = i64::from(r.sample.current_ua);
        let median = self.current.add(current);
        let voltage = self.voltage.add(i64::from(r.sample.voltage_uv));
        self.due = later(now, 10);
        if charging {
            if current < 0 && current.abs_diff(median) >= 500_000 {
                self.current = Median::default();
                self.report = self
                    .anchor
                    .map(|(_, v)| Remaining::Full(s(v.unsigned_abs())));
            }
            if self.current.len < N {
                self.due = later(now, 1);
                if !matches!(self.report, Some(Remaining::Full(_))) {
                    self.report = None;
                }
                return Ok(self.report);
            }
            let raw = full(r, median, voltage);
            let predicted = self.smooth(now, raw);
            self.report = Some(Remaining::Full(s(predicted.unsigned_abs())));
        } else {
            self.report = Some(Remaining::Empty(s(empty(r, median))));
        }
        Ok(self.report)
    }

    fn smooth(&mut self, now: Instant, raw: i64) -> i64 {
        let Some((then, old)) = self.anchor else {
            self.anchor = Some((now, raw));
            return raw;
        };
        let delta = (now.since(then).as_millis().min(i64::MAX as u128)) as i64;
        if delta <= 10_000 {
            return old;
        }
        let slope = ((raw - old) * 1_000_000 / delta).clamp(-2000, -100);
        let predicted = (old + slope * delta / 1_000_000).max(0);
        if delta > 60_000 {
            self.anchor = Some((now, predicted));
        }
        predicted
    }
}

fn later(now: Instant, seconds: u64) -> Option<Instant> {
    let at = now + s(seconds);
    (at > now).then_some(at)
}

// Piecewise linear ln(x) with x and result in thousandths.
fn logarithm(x: i64) -> i64 {
    const TABLE: [(i64, i64); 9] = [
        (1000, 0),
        (2000, 693),
        (4000, 1386),
        (6000, 1792),
        (8000, 2079),
        (16_000, 2773),
        (32_000, 3466),
        (64_000, 4159),
        (128_000, 4852),
    ];
    if x <= 1000 {
        return 0;
    }
    let mut lo = TABLE[0];
    for hi in &TABLE[1..] {
        if x <= hi.0 {
            return lo.1 + (hi.1 - lo.1) * (x - lo.0) / (hi.0 - lo.0);
        }
        lo = *hi;
    }
    lo.1
}

fn empty(r: Reading, median: i64) -> u64 {
    let ma = (median / 1000).max(100).unsigned_abs();
    let percent = u64::from(r.percent);
    let divisor = (ma * (10_500 + 20 * percent) / 100).max(100);
    u64::from(r.capacity_mah) * percent * 3600 / divisor
}

fn full(r: Reading, median: i64, voltage: i64) -> i64 {
    let capacity = i64::from(r.capacity_mah);
    let percent = i64::from(r.percent);
    let resistance = i64::from(r.resistance_mohm);
    let term = i64::from(r.termination_ma);
    let ma = (-median / 1000).max(term);
    let at_float = ma * (voltage / 1000) / i64::from((r.float_uv / 1000).max(1000));
    // Approximate 10.869 mV per percentage point to find the
    // constant-current to constant-voltage transition.
    let transition = 100 - (resistance * at_float + 5434) / 10_869;
    let cc = if r.adaptive || transition <= percent {
        0
    } else {
        capacity * (transition - percent) * 3600 / (ma.midpoint(at_float) * 100).max(100)
    };
    let ratio = if r.adaptive {
        ma * 1000 / term.max(100)
    } else {
        at_float * 1000 / (term + 1).max(100)
    };
    let mut tau = logarithm(ratio);
    if percent >= 95 {
        tau = tau * 2 * (100 - percent) / 10;
    }
    cc + capacity * resistance * tau * 3600 / 1_000_000_000
}

#[cfg(kani)]
mod proofs {
    #[kani::proof]
    fn usable_capacity() {
        let capacity: u32 = kani::any();
        let bp: u16 = kani::any();
        if let Some(value) = super::usable_mah(capacity, bp) {
            assert!(bp <= 10_000);
            assert!(value > 0);
        }
    }
    #[kani::proof]
    fn capacity_width() {
        let mah: u64 = kani::any();
        match super::report_mah(mah) {
            Some(v) => assert!(v > 0 && u64::from(v) == mah),
            None => assert!(mah == 0 || mah > u64::from(u16::MAX)),
        }
    }
}
