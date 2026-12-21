//! Adaptive wake thresholds and the sustained/instantaneous devfreq vote.
//! Linux drivers/devfreq/governor_bw_hwmon.c get_bw_and_set_irq.
use crate::{Config, Error, Fault, Invalid, Result, Zones};
use hw::{Diag, Sleep, error::BusError};
use interconnect::{Bandwidth, OperatingPoints, Path, Vote};
const MIN_MBPS: u32 = 500;
const HIST_PEAK_TOL: u16 = 60;
/// Governor parameters, with rates in MiB/s and durations in hardware windows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tuning<'a> {
    /// Hardware sample interval in milliseconds.
    pub sample_ms: u16,
    /// Additional sustained bandwidth.
    pub guard: u16,
    /// Percentage of the new sustained rate used on decreases.
    pub decay: u8,
    /// Sustained bandwidth as a percentage of instantaneous.
    pub io_percent: u16,
    /// Sustained bandwidth rounding step.
    pub step: u16,
    /// Percentage of a rising edge to add as headroom.
    pub up_scale: u16,
    /// Upward trigger percentage above the request.
    pub up_threshold: u8,
    /// Downward trigger percentage of the measurement.
    pub down_threshold: u8,
    /// Consecutive low windows for a down wake.
    pub down_count: u8,
    /// Retention of a recent high measurement.
    pub history: u8,
    /// Number of near-peak samples to activate hysteresis.
    pub trigger_count: u8,
    /// Trigger window and hold time.
    pub length: u8,
    /// Ignore hysteresis below or at this rate.
    pub idle: u16,
    /// Submit a sustained bandwidth request.
    pub use_average: bool,
    /// Optional rising peak prediction limits.
    pub zones: &'a [u32],
    /// Interconnect operating points.
    pub opps: OperatingPoints<'a>,
}

impl Tuning<'_> {
    /// linux: register_bw_hwmon. Board frequency tables are supplied separately.
    pub const LINUX: Self = Self {
        sample_ms: 50,
        guard: 100,
        decay: 90,
        io_percent: 16,
        step: 190,
        up_scale: 0,
        up_threshold: 10,
        down_threshold: 0,
        down_count: 3,
        history: 0,
        trigger_count: 3,
        length: 0,
        idle: 400,
        use_average: true,
        zones: &[],
        opps: OperatingPoints::DIRECT,
    };
    /// Validate Linux's tuning ranges before accepting traffic.
    pub fn validate(self) -> Result<()> {
        if !(1..=50).contains(&self.sample_ms)
            || self.guard > 2000
            || self.decay > 100
            || !(1..=400).contains(&self.io_percent)
            || !(50..=1000).contains(&self.step)
            || self.up_scale > 500
            || !(1..=100).contains(&self.up_threshold)
            || self.down_threshold > 90
            || self.down_count > 90
            || self.history > 90
            || self.trigger_count > 90
            || self.length > 90
            || self.idle > 2000
            || self.zones.len() > 10
            || self.zones.first() == Some(&0)
            || self.zones.windows(2).any(|w| w[0] >= w[1])
        {
            return Err(Invalid::Tuning.into());
        }
        Ok(())
    }
    fn limit(self, measured: u32) -> u32 {
        let peak = ratio(measured, 100, self.io_percent);
        let i = self.zones.partition_point(|v| *v < peak);
        let zone = self
            .zones
            .get(i)
            .copied()
            .unwrap_or_else(|| self.opps.select(u32::MAX));
        measured.max(percent(zone, self.io_percent))
    }
}
/// Direction of the latest threshold crossing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wake {
    /// Increasing bandwidth.
    Up,
    /// Low traffic.
    Down,
    /// Between thresholds.
    None,
}

/// One committed window in MiB/s before operating point selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decision {
    /// Crossing at the prior thresholds.
    pub wake: Wake,
    /// Peak rate in this sample.
    pub measured: u32,
    /// Prediction after history and hysteresis.
    pub requested: u32,
    /// Average and instantaneous interconnect request.
    pub vote: Vote,
}

/// linux: bytes_to_mbps. Floor bytes per second, then round up to MiB/s.
/// Accept the full nonnegative input range and saturate beyond the ABI.
#[must_use]
#[inline]
pub fn measured(bytes: u64, sample_ms: u16) -> Option<u32> {
    if sample_ms == 0 {
        return None;
    }
    let per_second = if let Some(count) = bytes.checked_mul(1000) {
        count / u64::from(sample_ms)
    } else {
        let rate = (u128::from(bytes) * 1000 / u128::from(sample_ms)).div_ceil(1 << 20);
        return Some(rate.min(u128::from(u32::MAX)) as u32);
    };
    Some(per_second.div_ceil(1 << 20).min(u64::from(u32::MAX)) as u32)
}
#[inline]
fn ratio(n: u32, mul: u16, div: u16) -> u32 {
    (u64::from(n) * u64::from(mul) / u64::from(div)).min(u64::from(u32::MAX)) as u32
}
#[inline]
fn percent(n: u32, pct: u16) -> u32 {
    ratio(n, pct, 100)
}
/// Downward smoothing without overflow or upward response delay.
#[inline]
#[must_use]
pub fn smooth(previous: u32, next: u32, decay: u8) -> u32 {
    if next >= previous || decay >= 100 {
        return next;
    }
    let d = u64::from(decay);
    ((u64::from(next) * d + u64::from(previous) * (100 - d)) / 100) as u32
}
/// IRQ bit scheduling, sample history and staged bandwidth request.
/// The hardware sampling interval is independent of the worker cadence.
pub struct Governor<'a> {
    tuning: Tuning<'a>,
    history: History,
    pending: Option<Bandwidth>,
}
#[derive(Clone, Copy, Debug, Default)]
struct History {
    up: u32,
    down: u32,
    last: u32,
    sustained: u32,
    high: u32,
    memory: u8,
    peak: u32,
    hits: u8,
    window: u8,
    hold: u8,
}
impl History {
    fn remember(&mut self, cfg: Tuning<'_>, n: u32) {
        if n > self.high || self.memory == 0 {
            self.high = n;
            self.memory = cfg.history;
        } else if n >= percent(self.high, HIST_PEAK_TOL) {
            self.memory = cfg.history;
        } else {
            self.memory -= 1;
        }
    }
    fn hysteresis(&mut self, cfg: Tuning<'_>, n: u32) -> u32 {
        if n > self.peak && n > MIN_MBPS {
            self.hits = 0;
            self.window = cfg.length;
            self.peak = n;
        }
        if n >= percent(self.peak, HIST_PEAK_TOL) && n > MIN_MBPS {
            self.hits = self.hits.saturating_add(1);
            if self.hits >= cfg.trigger_count || self.hold != 0 {
                self.hold = cfg.length;
            }
        }
        self.window = self.window.saturating_sub(1);
        self.hold = self.hold.saturating_sub(1);
        if self.window == 0 && self.hold == 0 {
            self.hits = 0;
            self.peak = 0;
        }
        if self.hold != 0 && n > u32::from(cfg.idle) {
            self.peak
        } else {
            0
        }
    }
    /// linux: get_bw_and_set_irq. Predict only on rising crossings.
    fn update(&mut self, cfg: Tuning<'_>, n: u32) -> Decision {
        let wake = if n > self.up {
            Wake::Up
        } else if n < self.down {
            Wake::Down
        } else {
            Wake::None
        };
        self.remember(cfg, n);
        let mut requested = n;
        if wake == Wake::Up {
            let extra = percent(n.saturating_sub(self.last), cfg.up_scale);
            requested = requested.saturating_add(extra).min(cfg.limit(n));
            if n < self.high {
                requested = requested.min(self.high);
            }
        }
        requested = requested.max(self.hysteresis(cfg, n));
        let low = n < MIN_MBPS;
        self.up = percent(
            if low {
                requested.max(MIN_MBPS)
            } else {
                requested
            },
            100 + u16::from(cfg.up_threshold),
        );
        self.down = if low {
            0
        } else {
            percent(n, u16::from(cfg.down_threshold))
        };
        self.last = requested;
        self.sustained = smooth(
            self.sustained,
            requested.saturating_add(u32::from(cfg.guard)),
            cfg.decay,
        );
        let step = u32::from(cfg.step);
        let average = if cfg.use_average {
            self.sustained.div_ceil(step).saturating_mul(step)
        } else {
            0
        };
        let peak = ratio(self.sustained, 100, cfg.io_percent);
        Decision {
            wake,
            measured: n,
            requested,
            vote: Vote { average, peak },
        }
    }
    fn zones(self, cfg: Config, tuning: Tuning<'_>) -> Result<Zones> {
        if !cfg.unit.is_power_of_two() {
            return Err(Invalid::Config.into());
        }
        // linux: bimc-bwmon.c set_zone_thres. Clamp to complete units.
        let bytes = u64::from(u32::MAX / cfg.unit * cfg.unit);
        let max = bytes * 1000 / u64::from(tuning.sample_ms);
        let high = u64::from(self.up) << 20;
        let medium = u64::from(self.down) << 20;
        let up = high.min(max);
        let down = if high > max || medium > high {
            medium
                .min((bytes - u64::from(cfg.unit)) * 1000 / u64::from(tuning.sample_ms))
                .min(up)
        } else {
            medium
        };
        Ok(Zones {
            window_ms: tuning.sample_ms,
            up,
            down,
            low: 0,
            down_samples: tuning.down_count,
        })
    }
}
impl<'a> Governor<'a> {
    /// Start fresh with a previously requested device peak in MiB/s.
    /// Initialize a stopped fabric to a nonzero threshold.
    pub fn new(tuning: Tuning<'a>, current: u32) -> Result<Self> {
        tuning.validate()?;
        let up = percent(current, tuning.io_percent).max(1);
        let history = History {
            up,
            down: up.min(MIN_MBPS),
            ..History::default()
        };
        Ok(Self {
            tuning,
            history,
            pending: None,
        })
    }
    /// Configuration for [crate::Controller::start] or recovery.
    pub fn zones(&self, cfg: Config) -> Result<Zones> {
        self.history.zones(cfg, self.tuning)
    }
    /// Raw thresholds in MiB/s, low and high respectively.
    #[must_use]
    pub const fn thresholds(&self) -> (u32, u32) {
        (self.history.down, self.history.up)
    }
    /// Uncommitted path demand, retained on an error or cancellation.
    #[must_use]
    pub const fn pending(&self) -> Option<Bandwidth> {
        self.pending
    }
    /// Simulate one sample without changing history.
    #[must_use]
    pub fn preview(&self, bytes: u64) -> Decision {
        self.stage(bytes).1
    }
    pub(crate) fn stage(&self, bytes: u64) -> (Self, Decision) {
        let mut history = self.history;
        let d = history.update(
            self.tuning,
            measured(bytes, self.tuning.sample_ms).unwrap_or(0),
        );
        let next = Self {
            tuning: self.tuning,
            history,
            pending: Some(d.vote.bandwidth(self.tuning.opps)),
        };
        (next, d)
    }
    /// Issue the staged request. On cancellation, recover the provider
    /// then retry without sampling the monitor again.
    pub async fn flush<B: ?Sized, P: Path<B> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        path: &mut P,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if let Some(vote) = self.pending {
            path.request(b, h, vote)
                .await
                .map_err(|e| match e.bus_kind() {
                    hw::Kind::Gone => Error::Gone,
                    k => Error::Device(Fault::Path(k)),
                })?;
            self.pending = None;
        }
        Ok(())
    }
    /// Withdraw the path after quiescing the monitor. Supersedes a
    /// deferred sample. Retry with [Self::flush] on a provider error.
    pub async fn release<B: ?Sized, P: Path<B> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        path: &mut P,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.pending = Some(Bandwidth::ZERO);
        self.flush(path, b, h).await
    }
}
