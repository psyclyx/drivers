//! Multi-step charging tables and charger rounding.
//!
//! linux: google_bms.c gbms_init_chg_table, gbms_aact_get_index,
//! gbms_msc_temp_idx, gbms_msc_voltage_idx_merge_tiers and
//! gbms_msc_round_fv_uv.
use crate::{Invalid, Result};
use core::time::Duration;
use hw::time::{ms, s};

/// One pack description. A zero rate disables charging at that point.
/// Temperature boundaries use millidegrees Celsius.
#[derive(Debug, Clone, Copy)]
pub struct Table<'a> {
    /// Increasing boundaries. The low edge is included and the high edge excluded.
    pub temperatures_mc: &'a [i32],
    /// Increasing voltage tiers in microvolts, before charger rounding.
    pub voltages_uv: &'a [u32],
    /// Percentage of pack capacity per hour, indexed by cycle group,
    /// temperature band and voltage tier, with voltage varying fastest.
    pub rates: &'a [u16],
    /// Empty for a single table. Otherwise, first cycle of each group,
    /// starting at zero.
    pub cycles: &'a [u32],
    /// Primary charger termination currents, one per temperature band.
    /// Zero or an empty table leaves this to the charger owner.
    pub topoff_ma: &'a [u16],
}

/// Time between fresh observations. A controller or protection alarm
/// may require servicing the devices sooner.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Ordinary multi-step check.
    pub update: Duration,
    /// Check when adjusting float voltage.
    pub constant_voltage: Duration,
}
impl Timeouts {
    /// MSC_DEFAULT_UPDATE_INTERVAL and GBMS_DEFAULT_CV_UPDATE_INTERVAL.
    pub const LINUX: Self = Self {
        update: s(30),
        constant_voltage: ms(2000),
    };
}

/// Pack-specific thresholds. Keep the independently approved voltage
/// and current limits on the charge manager's goals.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Float voltage step. Each tier is rounded down at attach.
    pub voltage_step_uv: u32,
    /// Charge current step. Zero disables current rounding.
    pub current_step_ua: u32,
    /// Buck float limit in thousandths of tier voltage.
    pub margin_permille: u16,
    /// Direct charging drop compensation in µV per mA. `None` disables
    /// charger voltage matching in direct mode.
    pub direct_uv_per_ma: Option<u16>,
    /// Permit direct compensation through the final voltage tier.
    pub allow_higher: bool,
    /// Width below the tier considered in regulation.
    pub accuracy_uv: u32,
    /// Maximum excess above the tier before pulling back.
    pub over_uv: u32,
    /// Minimum settling samples on a new band or voltage increase.
    pub debounce: u8,
    /// Constant-voltage samples to wait after pulling back.
    pub over_count: u8,
    /// Confirmation samples before switching voltage tiers.
    pub switch_count: u8,
    /// Temperature at which taper to zero current may finish a session.
    pub finish_mc: i32,
    /// Worker cadences.
    pub timeouts: Timeouts,
}
impl Config {
    /// Defaults when the corresponding GBMS properties are absent.
    /// For a different voltage resolution also supply the matching
    /// current step and voltage accuracy from the pack configuration.
    pub const LINUX: Self = Self {
        voltage_step_uv: 25_000,
        current_step_ua: 25_000,
        margin_permille: 1020,
        direct_uv_per_ma: None,
        allow_higher: false,
        accuracy_uv: 12_500,
        over_uv: 0,
        debounce: 3,
        over_count: 10,
        switch_count: 3,
        finish_mc: 0,
        timeouts: Timeouts::LINUX,
    };
}

fn increasing<T: Ord>(v: &[T]) -> bool {
    v.windows(2).all(|p| p[0] < p[1])
}
fn round(value: u64, step: u32) -> u64 {
    if step == 0 {
        return value;
    }
    let step = u64::from(step);
    (value + step / 2) / step * step
}

#[derive(Debug, Clone, Copy)]
pub(super) struct Profile<'a> {
    pub cfg: Config,
    table: Table<'a>,
    capacity: u16,
    offset: usize,
}
impl<'a> Profile<'a> {
    pub(super) fn new(t: Table<'a>, cfg: Config, capacity: u16, cycles: u32) -> Result<Self> {
        if cfg.timeouts.update.is_zero() || cfg.timeouts.constant_voltage.is_zero() {
            return Err(Invalid::Intervals.into());
        }
        if capacity == 0
            || cfg.voltage_step_uv == 0
            || cfg.margin_permille < 1000
            || cfg.switch_count == 0
            || cfg.direct_uv_per_ma == Some(0)
            || t.temperatures_mc.len() < 2
            || t.voltages_uv.is_empty()
            || !increasing(t.temperatures_mc)
            || !increasing(t.cycles)
            || t.cycles.first().is_some_and(|&c| c != 0)
        {
            return Err(Invalid::Profile.into());
        }
        let bands = t.temperatures_mc.len() - 1;
        let cells = bands
            .checked_mul(t.voltages_uv.len())
            .ok_or(Invalid::Profile)?;
        if cells.checked_mul(t.cycles.len().max(1)) != Some(t.rates.len())
            || (!t.topoff_ma.is_empty() && t.topoff_ma.len() != bands)
        {
            return Err(Invalid::Profile.into());
        }
        let mut previous = 0;
        for &uv in t.voltages_uv {
            let tier = uv / cfg.voltage_step_uv;
            if tier <= previous {
                return Err(Invalid::Profile.into());
            }
            previous = tier;
        }
        let max = t.rates.iter().copied().max().ok_or(Invalid::Profile)?;
        if round(
            u64::from(max) * u64::from(capacity) * 10,
            cfg.current_step_ua,
        ) > u64::from(u32::MAX)
        {
            return Err(Invalid::Profile.into());
        }
        let group = t.cycles.partition_point(|&c| c <= cycles).saturating_sub(1);
        Ok(Self {
            cfg,
            table: t,
            capacity,
            offset: group * cells,
        })
    }

    pub(super) fn band(self, mc: i32) -> Option<usize> {
        let i = self
            .table
            .temperatures_mc
            .partition_point(|&temp| mc >= temp);
        if i == 0 || i == self.table.temperatures_mc.len() {
            None
        } else {
            Some(i - 1)
        }
    }
    pub(super) fn topoff(self, band: usize) -> Option<u16> {
        self.table.topoff_ma.get(band).copied().filter(|v| *v != 0)
    }
    pub(super) fn prediction(self, band: usize, tier: usize) -> Result<charger::Point> {
        if band >= self.table.temperatures_mc.len() - 1 {
            return Err(Invalid::Profile.into());
        }
        // Three charge statistics buckets, even with more voltage tiers.
        // linux: batt_chg_vbat2tier, ttf_pwr_ratio.
        let tier = tier.min(2).min(self.table.voltages_uv.len() - 1);
        Ok(charger::Point {
            uv: self.voltage(tier),
            ua: self.current(band, tier),
        })
    }

    pub(super) fn current(self, band: usize, tier: usize) -> u32 {
        let i = self.offset + band * self.table.voltages_uv.len() + tier;
        let ua = u64::from(self.table.rates[i]) * u64::from(self.capacity) * 10;
        round(ua, self.cfg.current_step_ua) as u32
    }
    pub(super) fn voltage(self, tier: usize) -> u32 {
        let v = self.table.voltages_uv[tier];
        v - v % self.cfg.voltage_step_uv
    }
    pub(super) fn last(self, band: usize) -> usize {
        (0..self.table.voltages_uv.len())
            .rfind(|&i| self.current(band, i) != 0)
            .unwrap_or(0)
    }
    pub(super) fn seed(self, uv: u32, band: usize) -> usize {
        let end = self.table.voltages_uv.len() - 1;
        let mut tier = 0;
        while tier < end && uv > self.voltage(tier) {
            tier += 1;
        }
        if tier < end && self.voltage(tier) - uv < self.cfg.voltage_step_uv.saturating_mul(3) {
            tier += 1;
        }
        let cc = self.current(band, tier);
        while tier + 1 < end && cc == self.current(band, tier + 1) {
            tier += 1;
        }
        tier
    }
    pub(super) fn compensate(self, tier: usize, target: u64, direct: Option<(u16, u32)>) -> u32 {
        let base = self.voltage(tier);
        let limit = if let Some((ratio, ua)) = direct.filter(|&(_, ua)| ua != 0) {
            let top = self.voltage(self.table.voltages_uv.len() - 1);
            let direct_limit = u64::from(base) + u64::from(ua / 1000) * u64::from(ratio);
            if !self.cfg.allow_higher && direct_limit >= u64::from(top) {
                u64::from(top - self.cfg.voltage_step_uv)
            } else {
                direct_limit
            }
        } else {
            u64::from(base / 1000) * u64::from(self.cfg.margin_permille)
        };
        let step = self.cfg.voltage_step_uv;
        let representable = u32::MAX - u32::MAX % step;
        round(target.min(limit), step).min(u64::from(representable)) as u32
    }
}
