//! Load history and the simple-interactive / ALT DVFS governor.
//! Linux devfreq/google/governor_simpleinteractive.c, gs-devfreq.c.
use crate::{Counts, Invalid, Result, Sample};
use hw::{Instant, Ring, time::ms};
const MS: u64 = 1_000_000;
/// Per-domain dynamic frequency tuning. Load is in parts per thousand.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tuning {
    /// Minimum measurement period in milliseconds.
    pub sample_ms: u32,
    /// Maximum load hold interval in milliseconds.
    pub hold_ms: u32,
    /// Raise the floor above this load.
    pub hispeed_load: u32,
    /// High load floor.
    pub hispeed_khz: u32,
    /// Small change threshold.
    pub tolerance: u32,
}

impl Tuning {
    /// linux: include/soc/google/exynos-devfreq.h ALTDVFS defaults.
    pub const LINUX: Self = Self {
        sample_ms: 15,
        hold_ms: 100,
        hispeed_load: 99,
        hispeed_khz: 1_000_000,
        tolerance: 1,
    };
}
/// One descending memory to interconnect mapping in kHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Point {
    /// Memory frequency.
    pub memory: u32,
    /// Associated internal bus minimum.
    pub internal: u32,
}

/// Delay a reduction for recently changed rates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Delay {
    /// Inclusive lower edge of this policy range.
    pub khz: u32,
    /// Duration in milliseconds, rounded up to 10 ms.
    pub ms: u32,
}

impl Delay {
    /// Rounded duration used by simple-interactive.
    #[must_use]
    pub const fn duration_ms(self) -> u64 {
        (self.ms as u64).div_ceil(10) * 10
    }
}
/// One set of target loads and optional secondary votes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy<'a, const G: usize> {
    /// Target load in parts per thousand, per group.
    pub target: [u32; G],
    /// Measurement windows and boost policy.
    pub tuning: Tuning,
    /// Group whose memory demand maps to an INT vote.
    pub bus: Option<usize>,
    /// Descending MIF to INT table.
    pub levels: &'a [Point],
    /// Ascending delay ranges, empty to disable.
    pub delays: &'a [Delay],
}

impl<const G: usize> Policy<'_, G> {
    /// Linux defaults, no secondary or delay mapping.
    pub const LINUX: Self = Self {
        target: [75; G],
        tuning: Tuning::LINUX,
        bus: None,
        levels: &[],
        delays: &[],
    };
    /// Validate the complete policy before collecting any history.
    pub fn validate(&self) -> Result<()> {
        if G == 0 || self.target.contains(&0) {
            return Err(Invalid::Target.into());
        }
        if self.tuning.sample_ms == 0
            || self.tuning.hold_ms < self.tuning.sample_ms
            || self.delays.first().is_some_and(|d| d.khz != 0)
            || self.delays.windows(2).any(|w| w[0].khz >= w[1].khz)
        {
            return Err(Invalid::Tuning.into());
        }
        if self.bus.is_some_and(|i| i >= G)
            || self.bus.is_some() == self.levels.is_empty()
            || self.levels.iter().any(|l| l.memory == 0 || l.internal == 0)
            || self
                .levels
                .windows(2)
                .any(|w| w[0].memory <= w[1].memory || w[0].internal < w[1].internal)
        {
            return Err(Invalid::Map.into());
        }
        Ok(())
    }
    /// Select the least MIF key at or above the rate, saturating to
    /// the first or last mapping. linux: mif_to_int_freq.
    #[inline]
    #[must_use]
    pub fn internal(&self, memory: u32) -> u32 {
        self.levels
            .iter()
            .rev()
            .find(|p| p.memory >= memory)
            .or_else(|| self.levels.first())
            .map_or(0, |p| p.internal)
    }
    fn delay(&self, khz: u32) -> u64 {
        self.delays
            .iter()
            .rev()
            .find(|d| d.khz <= khz)
            .copied()
            .map_or(0, Delay::duration_ms)
    }
}
/// Aggregate external QoS votes in kHz. The cap wins conflicts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Strongest active minimum.
    pub minimum: u32,
    /// Tightest cap, rounded down to a supported level.
    pub maximum: u32,
}

impl Limits {
    /// No external constraints.
    pub const OPEN: Self = Self {
        minimum: 0,
        maximum: u32::MAX,
    };
    /// Apply both bounds.
    #[inline]
    #[must_use]
    pub fn clamp(self, khz: u32) -> u32 {
        khz.max(self.minimum).min(self.maximum)
    }
}
/// Frequency votes in kHz for a dedicated clock client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Requested MIF frequency.
    pub memory: u32,
    /// Secondary INT vote, zero when unused.
    pub internal: u32,
}

impl Request {
    /// Release both votes.
    pub const OFF: Self = Self {
        memory: 0,
        internal: 0,
    };
}
impl clock::PairPlan for Request {
    const OFF: Self = Self::OFF;
    fn khz(self) -> [u32; 2] {
        [self.memory, self.internal]
    }
}
/// One worker update.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decision {
    /// Rate demands including limits and delays.
    pub request: Request,
    /// Group with the largest estimated frequency.
    pub group: usize,
    /// Peak load of the selected group.
    pub load: u32,
    /// Suggested deferrable poll time.
    pub poll: Instant,
    /// Additional wakeup while above the minimum.
    pub slack: Option<Instant>,
    /// Reduction delayed until this instant.
    pub release: Option<Instant>,
}

/// Scale the raw busy counter to parts per thousand. An inactive
/// counter yields no new measurement.
#[inline]
#[must_use]
pub fn load(busy: u64, total: u64) -> Option<u32> {
    if total == 0 {
        return None;
    }
    if let Some(v) = busy.checked_mul(1000) {
        return Some((v / total).min(u64::from(u32::MAX)) as u32);
    }
    Some((u128::from(busy) * 1000 / u128::from(total)).min(u128::from(u32::MAX)) as u32)
}
/// Limit one ordinary transition to a factor of two. High load can
/// override the upward limit in the main governor.
#[inline]
#[must_use]
pub fn bounded(request: u32, current: u32) -> u32 {
    request.clamp(current / 2, current.saturating_mul(2))
}
#[derive(Clone, Copy, Debug, Default)]
struct Interval {
    ns: u64,
    load: u32,
}
#[derive(Clone, Copy)]
struct Track<const H: usize> {
    samples: [Interval; H],
    ring: Ring,
    ongoing: u64,
    total: u64,
    busy: u64,
    high: u32,
    low: u32,
    age: u64,
}
impl<const H: usize> Track<H> {
    fn empty() -> Self {
        Self {
            samples: [Interval::default(); H],
            ring: Ring::new(H as u32),
            ongoing: 0,
            total: 0,
            busy: 0,
            high: 0,
            low: 100,
            age: 0,
        }
    }
    fn reset(&mut self, target: u32) {
        self.ring.reset();
        self.ongoing = 0;
        self.total = 0;
        self.busy = 0;
        self.age = 0;
        self.high = if self.high >= target { target } else { 0 };
        self.low = target;
    }
    fn push(&mut self, interval: Interval) {
        if self.ring.is_full() {
            self.ring.pop();
        }
        if let Some(i) = self.ring.push() {
            self.samples[i.0 as usize] = interval;
        }
    }
    fn age_out(&mut self, cfg: Tuning) {
        let hold = u64::from(cfg.hold_ms) * MS;
        if self.age <= hold || self.ring.is_empty() {
            return;
        }
        let mut spent = self.ongoing;
        let mut i = self.ring.tail().0 as usize;
        let mut prior = || {
            i = if i == 0 { H - 1 } else { i - 1 };
            self.samples[i]
        };
        let newest = prior();
        self.high = newest.load;
        self.age = spent;
        let old_low = self.low;
        self.low = newest.load;
        if newest.load <= old_low.saturating_add(cfg.tolerance) {
            return;
        }
        spent = spent.saturating_add(newest.ns);
        // The Linux scan stops at the rear marker and at the hold time.
        for _ in 1..self.ring.len().saturating_sub(1) {
            if spent >= hold {
                break;
            }
            let older = prior();
            if older.load > self.high {
                self.high = older.load;
                self.age = spent;
            }
            self.low = self.low.min(older.load);
            spent = spent.saturating_add(older.ns);
        }
    }
    /// Accumulate through the minimum window, then track peak age and
    /// tolerate a short dip. linux: calculate_freq.
    fn evaluate(
        &mut self,
        cfg: Tuning,
        target: u32,
        current: u32,
        prior: u32,
        ns: u64,
        count: Counts,
    ) -> u32 {
        if count.ccnt != 0 {
            self.ongoing = self.ongoing.saturating_add(ns);
            self.age = self.age.saturating_add(ns);
            self.total = self.total.saturating_add(u64::from(count.ccnt));
            self.busy = self.busy.saturating_add(u64::from(count.pmcnt1));
            if self.ongoing > u64::from(cfg.sample_ms) * MS {
                let now = load(self.busy, self.total).unwrap_or(0);
                self.push(Interval {
                    ns: self.ongoing,
                    load: now,
                });
                self.total = 0;
                self.busy = 0;
                self.ongoing = 0;
                if now >= self.high {
                    self.high = now;
                    self.low = now;
                    self.age = 0;
                } else if now < self.low {
                    self.low = now;
                    if now < cfg.tolerance {
                        self.high = now;
                        self.age = 0;
                        return 0;
                    }
                }
            }
            self.age_out(cfg);
        }
        if self.high == target || self.total != 0 {
            prior
        } else {
            (u64::from(self.high) * u64::from(current) / u64::from(target)).min(u64::from(u32::MAX))
                as u32
        }
    }
}
/// Per-group load histories. H includes the reserved producer slot.
/// The reference uses ten slots.
pub struct Governor<'a, const G: usize, const H: usize = 10> {
    policy: Policy<'a, G>,
    track: [Track<H>; G],
    observed: u32,
    previous: Request,
    last: Option<Instant>,
    changed: Instant,
    release: Option<Instant>,
}
impl<'a, const G: usize, const H: usize> Governor<'a, G, H> {
    /// Validate all tables and bind an empty history. The host supplies
    /// a start time from the same clock used by [crate::Controller].
    pub fn new(policy: Policy<'a, G>, now: Instant) -> Result<Self> {
        policy.validate()?;
        if H < 2 || H > u32::MAX as usize {
            return Err(Invalid::Tuning.into());
        }
        Ok(Self {
            policy,
            track: [Track::empty(); G],
            observed: 0,
            previous: Request::OFF,
            last: None,
            changed: now,
            release: None,
        })
    }
    /// Clear all retained intervals on power loss.
    pub fn reset(&mut self, now: Instant) {
        self.track.fill(Track::empty());
        self.observed = 0;
        self.previous = Request::OFF;
        self.last = None;
        self.changed = now;
        self.release = None;
    }
    /// Minimum request between measurement windows, with updated
    /// external constraints. This does not advance the load history.
    #[must_use]
    pub fn constrained(&self, limits: Limits) -> Request {
        Request {
            memory: limits.clamp(self.previous.memory),
            internal: self.previous.internal,
        }
    }
    /// Update the clock votes from a complete, previously unused sample.
    /// Pass the rate actually applied at the start of this interval.
    /// linux: update_load, devfreq_simple_interactive_func.
    pub fn update<const N: usize>(
        &mut self,
        sample: &Sample<N, G>,
        current: u32,
        limits: Limits,
    ) -> Result<Decision> {
        let now = sample.end;
        if self.last.is_some_and(|last| now <= last) || sample.elapsed_ns == 0 || now < self.changed
        {
            return Err(Invalid::Time.into());
        }
        if current == 0 || limits.maximum == 0 {
            return Err(Invalid::Rate.into());
        }
        let cfg = self.policy.tuning;
        let mut winner = 0;
        let mut estimate = 0;
        let mut internal = 0;
        let changed = self.observed != current;
        for (i, track) in self.track.iter_mut().enumerate() {
            let target = self.policy.target[i];
            if changed {
                track.reset(target);
            }
            let value = track.evaluate(
                cfg,
                target,
                current,
                self.previous.memory,
                sample.elapsed_ns,
                sample.groups[i].count,
            );
            if self.policy.bus == Some(i) {
                internal = self.policy.internal(bounded(value, current));
            }
            if value > estimate {
                estimate = value;
                winner = i;
            }
        }
        let peak = self.track[winner].high;
        let mut memory = bounded(estimate, current);
        if peak > cfg.hispeed_load {
            memory = memory.max(cfg.hispeed_khz);
        }
        self.previous = Request { memory, internal };
        let mut request = self.constrained(limits);
        if changed {
            let delay = self.policy.delay(memory.max(limits.minimum));
            self.release = (delay != 0).then(|| self.changed + ms(delay));
        }
        if request.memory < current
            && limits.maximum > current
            && self.release.is_some_and(|until| now < until)
        {
            request.memory = current;
        } else {
            self.release = None;
            self.changed = now;
        }
        self.last = Some(now);
        self.observed = current;
        Ok(Decision {
            request,
            group: winner,
            load: peak,
            poll: now + ms(u64::from(cfg.sample_ms) * 2),
            slack: (request.memory > limits.minimum).then(|| now + ms(u64::from(cfg.hold_ms))),
            release: self.release,
        })
    }
}
