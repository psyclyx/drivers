//! Battery time-to-full prediction. linux: google_ttf.c ttf_soc_estimate,
//! ttf_ref_cc, ttf_init_soc_parse_dt, ttf_stats_update and google_battery.c
//! batt_chg_stats_soc_update. Supply fresh endpoint values in basis points
//! and keep a separate history for each qualified pack and reference table.
//! These estimates and learned times are independent of charging limits.
use crate::{Invalid, Result};
mod power;
pub use power::{Activity, Input, Power, Rest};
pub(crate) mod learn;

/// Qualified full-speed elapsed seconds at each whole percent.
/// The upper breakpoint of each segment is inclusive.
#[derive(Clone, Copy, Debug)]
pub struct Reference<'a> {
    steps: &'a [(u8, u16)],
    scaled: u32,
}
impl<'a> Reference<'a> {
    /// Supply pack mAh and strictly increasing (last percent, seconds)
    /// pairs covering 0 through 100. Preserve the 101-point reference
    /// scaling used by the firmware-facing battery driver.
    pub fn new(capacity_mah: u16, steps: &'a [(u8, u16)]) -> Result<Self> {
        if capacity_mah == 0
            || steps.last().map(|x| x.0) != Some(100)
            || steps.iter().any(|x| x.1 == 0)
            || steps.windows(2).any(|w| w[0].0 >= w[1].0)
        {
            return Err(Invalid::Profile.into());
        }
        Ok(Self {
            steps,
            scaled: u32::from(capacity_mah) * 100 / 101,
        })
    }
    fn at(self, percent: u8) -> Bin {
        let index = self.steps.partition_point(|x| x.0 < percent);
        Bin {
            charge_mah: self.scaled * u32::from(percent) / 100,
            seconds: u32::from(self.steps[index].1),
        }
    }
    /// Factory values at one whole percentage point.
    pub fn point(self, percent: u8) -> Option<Bin> {
        (percent <= 100).then(|| self.at(percent))
    }
}
/// One interval beginning at a whole percentage point.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Bin {
    /// Cumulative charge at entry, in mAh. Zero denotes missing data.
    pub charge_mah: u32,
    /// Time spent in the interval, in seconds. Zero denotes missing data.
    pub seconds: u32,
}
impl Bin {
    const EMPTY: Self = Self {
        charge_mah: 0,
        seconds: 0,
    };
    fn current(self, next: Self) -> u32 {
        if self.charge_mah == 0 || self.seconds == 0 || next.charge_mah <= self.charge_mah {
            return 0;
        }
        let current = u64::from(next.charge_mah - self.charge_mah) * 3600 / u64::from(self.seconds);
        u32::try_from(current).unwrap_or(0)
    }
}

/// The ongoing charge event. Pass only intervals on the active pack.
#[derive(Debug)]
pub struct Session {
    bins: [Bin; 101],
    first: u8,
    last: Option<u8>,
}
impl Session {
    /// Displayed capacity at connection, in whole percent.
    pub const fn new(first: u8) -> Result<Self> {
        if first > 100 {
            return Err(crate::Error::Invalid(Invalid::Request));
        }
        Ok(Self {
            bins: [Bin::EMPTY; 101],
            first,
            last: None,
        })
    }
    /// Record a gauge observation. SOC is in basis points, elapsed time
    /// since the preceding report in seconds. Backwards steps are ignored.
    /// The first report establishes the starting interval.
    pub fn record(&mut self, soc: u16, seconds: u32, charge_mah: u32) -> Result<()> {
        if soc > 10_000 {
            return Err(Invalid::Request.into());
        }
        let index = (soc / 100) as u8;
        if self.last.is_some_and(|last| index < last) {
            return Ok(());
        }
        let elapsed = if let Some(last) = self.last {
            self.bins[usize::from(last)]
                .seconds
                .checked_add(seconds)
                .ok_or(Invalid::Intervals)?
        } else {
            0
        };
        let next = &mut self.bins[usize::from(index)];
        if next.seconds == 0 {
            next.charge_mah = charge_mah;
        }
        if let Some(last) = self.last {
            self.bins[usize::from(last)].seconds = elapsed;
        }
        self.last = Some(index);
        Ok(())
    }
    /// Measurements for a recorded interval, including partial buckets.
    pub fn point(&self, percent: u8) -> Option<Bin> {
        self.bins.get(usize::from(percent)).copied()
    }
}

/// Rolling measurements. Persist only with a matching pack and reference.
#[derive(Debug)]
pub struct History {
    /// Slots for 0 through 100 percent. The last slot supplies a final
    /// charge measurement for the preceding interval.
    pub bins: [Bin; 101],
}
impl Default for History {
    fn default() -> Self {
        Self {
            bins: [Bin::EMPTY; 101],
        }
    }
}

/// Time and peak scaling ratio for a requested range.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Estimate {
    /// Seconds until the requested endpoint.
    pub seconds: u32,
    /// Largest ratio in percent, zero for an entirely observed range.
    pub max_ratio: u32,
}
impl Estimate {
    /// Apply an optional maximum reportable ratio, as in gbatt_get_ttf.
    /// Zero disables suppression.
    pub const fn report(self, limit: u32) -> u32 {
        if limit != 0 && self.max_ratio >= limit {
            0
        } else {
            self.seconds
        }
    }
}
impl History {
    fn ratio(&self, reference: Reference<'_>, p: u8, power: Power) -> Result<u32> {
        let i = usize::from(p);
        let pair = (self.bins[i], self.bins[i + 1]);
        let current = if pair.0.charge_mah != 0
            && pair.0.seconds != 0
            && pair.0.charge_mah < pair.1.charge_mah
        {
            pair.0.current(pair.1)
        } else {
            reference.at(p).current(reference.at(p + 1))
        };
        power.ratio(p, current)
    }

    /// Estimate time over `[start, end)` in basis points. Complete intervals
    /// already observed in this session retain their measured duration.
    /// Partial endpoints use the predictor. If both lie in one percent
    /// interval, charge only the requested fraction once.
    pub fn estimate(
        &self,
        reference: Reference<'_>,
        power: Power,
        session: &Session,
        start: u16,
        end: u16,
    ) -> Result<Estimate> {
        if end > 10_000 || end < start {
            return Err(Invalid::Request.into());
        }
        let mut peak = 0;
        let mut total = 0u64;
        let mut pos = start;
        while pos < end {
            let index = (pos / 100) as u8;
            let i = usize::from(index);
            let next = end.min((pos / 100 + 1) * 100);
            let length = next - pos;
            let portion = if length == 100
                && index >= session.first
                && session.last.is_some_and(|last| index < last)
            {
                u64::from(session.bins[i].seconds) * 100
            } else {
                let ratio = self.ratio(reference, index, power)?;
                peak = peak.max(ratio);
                let learned = self.bins[i].seconds;
                let time = if learned == 0 {
                    reference.at(index).seconds
                } else {
                    learned
                };
                let scaled = u64::from(time) * u64::from(ratio);
                scaled
                    .checked_mul(u64::from(length))
                    .ok_or(Invalid::Intervals)?
                    / 100
            };
            total = total.checked_add(portion).ok_or(Invalid::Intervals)?;
            pos = next;
        }
        let seconds = u32::try_from(total / 100).map_err(|_| Invalid::Intervals)?;
        Ok(Estimate {
            seconds,
            max_ratio: peak,
        })
    }
}
