//! Capacity-based battery health index with pack-specific bounds (ACHI_B).
//! linux: google_battery.c bhi_cap_data_update, bhi_get_capacity_bound,
//! bhi_calc_cap_index and bhi_calc_health_status. Reporting only. Charge
//! limits use the qualified pack profile independently of this estimate.
use crate::{Invalid, Result};

/// Number of hundred-cycle points in each firmware curve.
pub const POINTS: usize = 10;

/// Capacity bounds and reporting thresholds for a qualified pack.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    /// Rated pack capacity in mAh.
    pub pack_mah: u16,
    /// Lower capacity limits in mAh at cycles 100 through 1,000.
    pub lower: [u16; POINTS],
    /// Upper limits in mAh on the same axis.
    pub upper: [u16; POINTS],
    /// Defer reporting below this cycle if the lower limit is zero.
    pub grace: u16,
    /// Highest whole percentage classified as marginal.
    pub marginal: u8,
    /// Highest whole percentage indicating replacement.
    pub replacement: u8,
}

/// Health of a pack at one measurement. Independent of charger routing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// No lower bound and still within the learning grace period.
    Learning,
    /// Recalibration has been scheduled and the estimate is provisional.
    Recalibrating,
    /// Above both thresholds.
    Nominal,
    /// At or below the marginal threshold only.
    Marginal,
    /// At or below the replacement threshold.
    Replacement,
}

/// Health report in the units used by the firmware and host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Report {
    /// Bounded full capacity in mAh.
    pub capacity_mah: u16,
    /// Bounded index in hundredths of one percent.
    pub index: u16,
    /// Classification of the rounded index.
    pub status: Status,
}

impl Report {
    /// Whole percent with half-percent ties rounded up.
    #[must_use]
    pub const fn percent(self) -> u8 {
        round(self.index)
    }
}

const fn round(index: u16) -> u8 {
    ((index as u32 + 50) / 100) as u8
}

// The last segment continues past 1,000 cycles. The signed division
// rounds toward zero, including for a decreasing capacity curve.
fn bound(points: &[u16; POINTS], cycles: u16) -> Result<u16> {
    if cycles <= 100 {
        return Ok(points[0]);
    }
    let segment = (cycles / 100).min(POINTS as u16 - 1);
    let i = usize::from(segment);
    let start = i64::from(points[i - 1]);
    let delta = i64::from(points[i]) - start;
    let steps = i64::from(cycles) - i64::from(segment) * 100;
    u16::try_from(start + steps * delta / 100).map_err(|_| Invalid::Profile.into())
}

impl Profile {
    /// Linux fallback when pack-specific bounds are absent. Override the
    /// limits and thresholds with those for the selected pack.
    #[must_use]
    pub const fn linux(pack_mah: u16) -> Self {
        Self {
            pack_mah,
            lower: [(pack_mah as u32 * 60 / 100) as u16; POINTS],
            upper: [pack_mah; POINTS],
            grace: 200,
            marginal: 80,
            replacement: 70,
        }
    }

    fn status(&self, cycles: u16, lower: u16, scheduled: bool, percent: u8) -> Status {
        if lower == 0 && cycles < self.grace {
            Status::Learning
        } else if scheduled {
            Status::Recalibrating
        } else if percent <= self.replacement {
            Status::Replacement
        } else if percent <= self.marginal {
            Status::Marginal
        } else {
            Status::Nominal
        }
    }

    /// Use the signed nominal full-capacity loss from the gauge history.
    /// Supply the gauge design capacity in µAh and whole cycle count from
    /// the same pack. Use a zero loss for a new pack without a full window.
    /// Never substitute zero for a failed history read.
    pub fn report(
        &self,
        design_uah: u32,
        loss: i8,
        cycles: u16,
        recalibration_scheduled: bool,
    ) -> Result<Report> {
        if self.pack_mah == 0
            || self.replacement > self.marginal
            || self.marginal > 100
            || self.lower.iter().any(|&v| v > self.pack_mah)
            || self.upper.iter().any(|&v| v < self.pack_mah)
        {
            return Err(Invalid::Profile.into());
        }
        if design_uah == 0 || !(-27..=100).contains(&loss) {
            return Err(Invalid::Request.into());
        }
        let low = bound(&self.lower, cycles)?;
        let high = bound(&self.upper, cycles)?;
        if low > self.pack_mah || high < self.pack_mah {
            return Err(Invalid::Profile.into());
        }
        let pack = u64::from(self.pack_mah);
        // Preserve the two integer truncations in the vendor calculation.
        // First normalize the gauge measurement to a pack percentage, then
        // convert that percentage back to whole mAh for the bounds.
        let ratio = u64::from((100 - i16::from(loss)).cast_unsigned());
        let normalized = ratio * u64::from(design_uah) / (1000 * pack);
        let capacity = (normalized * pack / 100).clamp(u64::from(low), u64::from(high));
        let index = (capacity * 10_000 / pack).min(10_000) as u16;
        Ok(Report {
            capacity_mah: capacity as u16,
            index,
            status: self.status(cycles, low, recalibration_scheduled, round(index)),
        })
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;

    #[kani::proof]
    fn health_status_priority() {
        let mut profile = Profile::linux(1000);
        profile.grace = kani::any();
        profile.replacement = kani::any();
        profile.marginal = kani::any();
        kani::assume(profile.replacement <= profile.marginal && profile.marginal <= 100);
        let cycle: u16 = kani::any();
        let lower: u16 = kani::any();
        let index: u16 = kani::any();
        kani::assume(index <= 10_000);
        let scheduled: bool = kani::any();
        let pct = round(index);
        assert!(pct <= 100);
        match profile.status(cycle, lower, scheduled, pct) {
            Status::Learning => assert!(lower == 0 && cycle < profile.grace),
            Status::Recalibrating => assert!(scheduled),
            Status::Nominal => assert!(!scheduled && pct > profile.marginal),
            Status::Marginal => {
                assert!(!scheduled && pct <= profile.marginal && pct > profile.replacement)
            }
            Status::Replacement => assert!(!scheduled && pct <= profile.replacement),
        }
    }
    #[kani::proof]
    #[kani::unwind(11)]
    fn health_knots() {
        let cycles: u16 = kani::any();
        kani::assume(cycles <= 1000);
        let fixed: u16 = kani::any();
        assert_eq!(bound(&[fixed; POINTS], cycles), Ok(fixed));
        let points: [u16; POINTS] = kani::any();
        let i: u8 = kani::any();
        kani::assume(i < 10);
        assert_eq!(
            bound(&points, 100 * (u16::from(i) + 1)),
            Ok(points[usize::from(i)])
        );
    }
}
