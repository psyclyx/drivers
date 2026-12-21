//! QG cycle accounting and charge capacity learning.
//!
//! The owner qualifies the battery and supplies the coulomb counter and
//! raw battery estimates. Only count each observation once. Stage any
//! changed fields in the current pack's [`History`]. Commit with
//! [`Storage::store_history`](crate::Storage::store_history), retrying
//! the same snapshot on interruption. Create new state after a pack
//! change. Do not carry a session across a counter reset.
//!
//! linux: drivers/power/supply/qcom/{fg-alg.c,qpnp-qg.c}.
use crate::{
    Invalid, Result,
    sdam::History,
    soc::{Power, Status},
};

/// Starts of charge excursions in the eight QG cycle buckets.
#[derive(Debug, Default, Clone)]
pub struct Cycles {
    starts: [Option<u8>; 8],
    last: Option<u8>,
}
impl Cycles {
    /// Track a charge interval. Return whether any stored count changed.
    /// The register uses truncation. Cycle accounting uses rounding.
    pub fn update(&mut self, history: &mut History, monotonic: u8, power: Power) -> Result<bool> {
        let raw = cycle_code(monotonic).ok_or(Invalid::Soc)?;
        let bucket = raw / 32;
        let mut changed = false;
        if power.status == Status::Charging {
            if self.last != Some(bucket) {
                self.starts[usize::from(bucket)].get_or_insert(raw);
            }
        } else if power.done || !power.connected {
            for (i, start) in self.starts.iter_mut().enumerate() {
                if start.is_some_and(|a| raw.saturating_sub(a) > 16) {
                    let n = &mut history.cycles[i];
                    changed |= *n != u16::MAX;
                    *n = n.saturating_add(1);
                    *start = None;
                    self.last = Some(i as u8);
                }
            }
        }
        Ok(changed)
    }
}

const fn cycle_code(percent: u8) -> Option<u8> {
    if percent > 100 {
        None
    } else {
        Some(((percent as u16 * 255 + 50) / 100) as u8)
    }
}
impl History {
    /// Linux reports the integer mean of the eight bucket counts.
    pub fn cycle_count(&self) -> u16 {
        (self.cycles.iter().copied().map(u32::from).sum::<u32>() / 8) as u16
    }
}

/// Qualified capacity measurement at the beginning or end of charging.
#[derive(Debug, Clone, Copy)]
pub struct Reading {
    /// Raw battery estimate in basis points, up to 10,000.
    pub battery_bp: u16,
    /// Cumulative coulomb count in basis points of learned capacity.
    /// May exceed full. The caller supplies a continuous counter.
    pub counter_bp: i32,
    /// Positive discharge current from the most recent FIFO sample.
    pub current_ua: i32,
    /// Pack temperature.
    pub temperature_mc: i32,
}

/// Session acceptance and capacity bounds. Fractions are parts per
/// thousand, matching the driver's tenths of a percent.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Minimum and maximum acceptable starting percentage, inclusive.
    pub start: [u8; 2],
    /// Minimum and maximum learning temperatures, inclusive.
    pub temperature_mc: [i32; 2],
    /// Maximum allowed decrease per session.
    pub decrease: u16,
    /// Maximum allowed increase per session.
    pub increase: u16,
    /// Absolute limits below and above the nominal rating.
    /// Zero disables that bound.
    pub bounds: [u16; 2],
    /// Enable weighted learning on partial charge sessions when set.
    /// The value is the minimum gain in rounded battery percentage.
    pub weighted: Option<u8>,
}
impl Config {
    /// PMIC5 defaults from qg_parse_cl_dt.
    pub const LINUX: Self = Self {
        start: [10, 15],
        temperature_mc: [15_000, 50_000],
        decrease: 20,
        increase: 10,
        bounds: [500, 100],
        weighted: None,
    };
    /// The optional weighted mode starts at 15 percent or higher.
    pub const WEIGHTED: Self = Self {
        start: [15, 100],
        weighted: Some(10),
        ..Self::LINUX
    };
    fn valid(self) -> bool {
        self.start[0] <= self.start[1]
            && self.start[1] <= 100
            && self.temperature_mc[0] <= self.temperature_mc[1]
            && self.decrease < 1000
            && self.increase <= 1000
            && self.bounds[0] < 1000
            && self.bounds[1] <= 1000
            && self.weighted.is_none_or(|n| (1..=100).contains(&n))
    }
}

const MAX_UAH: i64 = i16::MAX as i64 * 1000 + 999;
fn percent(bp: u16) -> u16 {
    (bp + 50) / 100
}

#[derive(Debug, Clone, Copy)]
struct Start {
    battery_bp: u16,
    counter_bp: i32,
}
/// Learned capacity in microamp hours and a pending charge excursion.
#[derive(Debug, Clone)]
pub struct Capacity {
    config: Config,
    nominal: u32,
    learned: u32,
    start: Option<Start>,
}
impl Capacity {
    /// Qualify a retained capacity against the pack. Empty records or
    /// deviations over 50 percent start at the nominal rating.
    pub fn new(config: Config, nominal_uah: u32, history: &History) -> Result<Self> {
        if !config.valid() || !(1000..=MAX_UAH).contains(&i64::from(nominal_uah)) {
            return Err(Invalid::Capacity.into());
        }
        let mut learned = u32::from(history.learned_mah) * 1000;
        if learned.abs_diff(nominal_uah) > nominal_uah / 2 || i64::from(learned) > MAX_UAH {
            learned = nominal_uah;
        }
        Ok(Self {
            config,
            nominal: nominal_uah,
            learned,
            start: None,
        })
    }

    /// Current capacity, preserving sub-mAh precision between updates.
    pub const fn learned_uah(&self) -> u32 {
        self.learned
    }

    /// Copy whole mAh into an existing history, preserving unrelated fields.
    pub fn stage(&self, history: &mut History) {
        history.learned_mah = (self.learned / 1000) as u16;
    }
    /// True while a session is accumulating charge.
    pub const fn active(&self) -> bool {
        self.start.is_some()
    }
    /// Discard an unfinished session on missing measurements or reset.
    pub fn abort(&mut self) {
        self.start = None;
    }

    /// Track one measurement. A completed, qualified session returns
    /// the new capacity. An out-of-band temperature aborts learning.
    pub fn update(&mut self, p: Power, r: Reading) -> Result<Option<u32>> {
        if r.battery_bp > 10_000 {
            return Err(Invalid::Soc.into());
        }
        let [low, high] = self.config.temperature_mc;
        if !(low..=high).contains(&r.temperature_mc) {
            self.abort();
            return Ok(None);
        }
        if let Some(start) = self.start {
            if p.done || (!p.connected && self.config.weighted.is_some()) {
                self.abort();
                if let Some(value) = self.finish(start, r)? {
                    self.learned = value;
                    return Ok(Some(value));
                }
            } else if !p.connected || p.status == Status::Idle && self.config.weighted.is_none() {
                self.abort();
            }
        } else {
            let [min, max] = self.config.start;
            if p.connected
                && !p.done
                && p.status == Status::Charging
                && r.current_ua < -100_000
                && (u16::from(min)..=u16::from(max)).contains(&percent(r.battery_bp))
            {
                self.start = Some(Start {
                    battery_bp: r.battery_bp,
                    counter_bp: r.counter_bp,
                });
            }
        }
        Ok(None)
    }
    fn finish(&self, start: Start, r: Reading) -> Result<Option<u32>> {
        let delta = i64::from(r.counter_bp) - i64::from(start.counter_bp);
        if delta <= 0 {
            return Ok(None);
        }
        let learned = i64::from(self.learned);
        let initial = learned * i64::from(start.battery_bp) / 10_000;
        // Preserve the two integer truncations in cap_learning_process_full_data.
        let gained = learned * (delta / 100) / 100 + learned * (delta % 100) / 10_000;
        let candidate = if let Some(min) = self.config.weighted {
            if percent(r.battery_bp) < percent(start.battery_bp) + u16::from(min) {
                return Ok(None);
            }
            let residual = learned * i64::from(10_000 - r.battery_bp) / 10_000;
            let change = initial + gained + residual - learned;
            learned + change * i64::from(r.battery_bp - start.battery_bp) / 10_000
        } else {
            if delta < 5000 {
                return Ok(None);
            }
            initial + gained
        };
        self.limit(candidate).map(Some)
    }
    fn limit(&self, raw: i64) -> Result<u32> {
        let c = self.config;
        let learned = i64::from(self.learned);
        let nominal = i64::from(self.nominal);
        let mut value = raw.clamp(
            learned * i64::from(1000 - c.decrease) / 1000,
            learned * i64::from(1000 + c.increase) / 1000,
        );
        // As in cap_learning_post_process, the nominal limits apply
        // to the unbounded candidate and take priority over step limits.
        let [down, up] = c.bounds;
        let maximum = nominal * i64::from(1000 + up) / 1000;
        let minimum = nominal * i64::from(1000 - down) / 1000;
        if up != 0 && raw > maximum {
            value = maximum;
        }
        if down != 0 && raw < minimum {
            value = minimum;
        }
        if !(1000..=MAX_UAH).contains(&value) {
            return Err(Invalid::Capacity.into());
        }
        Ok(value.unsigned_abs() as u32)
    }
}

#[cfg(kani)]
mod proofs {
    #[kani::proof]
    fn buckets() {
        let input: u8 = kani::any();
        let Some(code) = super::cycle_code(input) else {
            assert!(input > 100);
            return;
        };
        assert!(input <= 100);
        assert!(code / 32 < 8);
        assert!((u16::from(input) * 255).abs_diff(u16::from(code) * 100) <= 50);
    }
}
