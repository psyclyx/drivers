//! Input and cell current estimates via google_ttf.c ttf_pwr_icl,
//! ttf_pwr_ibatt, ttf_pwr_equiv_icl and ttf_pwr_ratio.
use super::super::{Adapter, MultiStep};
use crate::{Invalid, Result};

/// Measured current integrals for one voltage tier or the rest phase.
/// Start fresh on each new charging session.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Activity {
    seconds: u32,
    active: u32,
    input: u64,
    cell: i64,
}
impl Activity {
    /// Add a time interval. Count fast and taper intervals as active.
    /// Input limit and signed cell current use milliamps.
    /// linux: google_bms.c gbms_stats_update_tier.
    pub fn push(&mut self, seconds: u32, active: bool, input_ma: u32, cell_ma: i32) -> Result<()> {
        // The time bound also bounds both products summed over all samples.
        let total = self
            .seconds
            .checked_add(seconds)
            .ok_or(Invalid::Intervals)?;
        self.seconds = total;
        if active {
            self.active += seconds;
        }
        self.input += u64::from(seconds) * u64::from(input_ma);
        self.cell += i64::from(seconds) * i64::from(cell_ma);
        Ok(())
    }

    /// Use measured averages only after one minute of active charging.
    /// Return the input limit and magnitude of cell current, in milliamps.
    pub fn currents(self, adapter: Adapter) -> (u32, u32) {
        if self.active <= 60 {
            return (u32::from(adapter.amperage) * 100, 0);
        }
        (
            (self.input / u64::from(self.seconds)) as u32,
            (self.cell / i64::from(self.seconds)).unsigned_abs() as u32,
        )
    }
}

/// Optional scheduled rest phase.
#[derive(Clone, Copy, Debug)]
pub struct Rest {
    /// First whole percentage point at which the phase applies.
    pub percent: u8,
    /// Rest current or pack capacity scaled by the pause rate, in mA.
    pub current_ma: u32,
    /// Activity during rest only.
    pub measured: Activity,
}

/// Conditions used for a prediction. This is independent of source
/// negotiation and must never program a current limit.
#[derive(Clone, Copy, Debug)]
pub struct Input {
    /// Peak adapter rating for this attachment.
    pub adapter: Adapter,
    /// Current charge vote, in microamps. Zero means no vote.
    pub vote_ua: u32,
    /// Measurements for the selected tier.
    pub measured: Activity,
    /// Optional current change at the scheduled rest threshold.
    pub rest: Option<Rest>,
}

/// Effective charge current for a known band and voltage tier.
#[derive(Clone, Copy, Debug)]
pub struct Power {
    profile_ma: u32,
    active_ma: u32,
    rest: Option<(u8, u32)>,
}

impl MultiStep<'_> {
    /// Apply the validated pack table to time estimates for this band
    /// and voltage tier. Supply the band from a qualified pack reading.
    pub fn prediction(&self, band: usize, tier: usize, input: Input) -> Result<Power> {
        let point = self.profile.prediction(band, tier)?;
        Power::new(point, input)
    }
}
impl Power {
    fn new(point: charger::Point, input: Input) -> Result<Self> {
        let voltage_mv = point.uv / 1000;
        let profile_ma = point.ua / 1000;
        if voltage_mv == 0 || profile_ma == 0 || input.rest.is_some_and(|r| r.percent > 100) {
            return Err(Invalid::Profile.into());
        }
        // Adapter voltage in 100 mV units. Apply the integer percent
        // ratio before the 95% conversion efficiency.
        let ratio = u32::from(input.adapter.voltage) * 10_000 / voltage_mv;
        let available = |measured: Activity, rest_ma: u32| {
            let (limit, mut cell) = measured.currents(input.adapter);
            let equivalent = u64::from(limit) * u64::from(ratio) * 95 / 10_000;
            let vote = input.vote_ua / 1000;
            if cell == 0 && rest_ma != 0 {
                cell = rest_ma;
            } else if vote != 0 && (cell == 0 || vote < cell) {
                cell = vote;
            }
            let cap = if cell == 0 {
                profile_ma
            } else {
                cell.min(profile_ma)
            };
            equivalent.min(u64::from(cap)) as u32
        };
        let active_ma = available(input.measured, 0);
        let rest = input
            .rest
            .map(|r| (r.percent, available(r.measured, r.current_ma)));
        Ok(Self {
            profile_ma,
            active_ma,
            rest,
        })
    }
    /// Effective cell current in milliamps.
    pub fn current(self, percent: u8) -> u32 {
        match self.rest {
            Some((at, ma)) if percent >= at => ma,
            _ => self.active_ma,
        }
    }
    pub(super) fn ratio(self, percent: u8, reference_ma: u32) -> Result<u32> {
        let actual = self.current(percent);
        if actual == 0 {
            return Err(Invalid::Request.into());
        }
        let demand = if reference_ma == 0 {
            self.profile_ma
        } else {
            reference_ma
        };
        let ratio = (u64::from(demand) * 100 / u64::from(actual)).max(100);
        u32::try_from(ratio).map_err(|_| Invalid::Request.into())
    }
}
