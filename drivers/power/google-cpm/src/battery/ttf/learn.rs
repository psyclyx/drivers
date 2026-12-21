//! Conservative time and charge updates. linux: google_ttf.c
//! ttf_soc_update, ttf_soc_qual_elap and ttf_soc_qual_cc.
use super::{History, Power, Reference, Session};
use crate::{Invalid, Result};

// Average one observation, bound its movement from the previous
// value and then limit it to 20 percent either side of the reference.
pub(crate) fn bounded(reference: u32, current: u32, sample: u32, step: u32) -> u32 {
    let old = if current == 0 { reference } else { current };
    let next = old
        .midpoint(sample)
        .clamp(old.saturating_sub(step), old.saturating_add(step));
    let base = u64::from(reference);
    u64::from(next).clamp(base * 80 / 100, base * 120 / 100) as u32
}

impl History {
    /// Update once per completed session. Supply up to three
    /// (first whole percent, power) pairs in ascending order.
    /// Skip sessions shorter than three percent and exclude the two
    /// partial endpoints. An unavailable or heavily throttled interval
    /// can update charge without updating elapsed time.
    pub fn learn(
        &mut self,
        reference: Reference<'_>,
        session: &Session,
        tiers: &[(u8, Power)],
    ) -> Result<()> {
        if !(1..=3).contains(&tiers.len())
            || tiers[0].0 != 0
            || tiers[tiers.len() - 1].0 > 100
            || tiers.windows(2).any(|w| w[0].0 >= w[1].0)
        {
            return Err(Invalid::Profile.into());
        }
        let Some(last) = session.last else {
            return Ok(());
        };
        if last.saturating_sub(session.first) < 3 {
            return Ok(());
        }
        let Some(first) =
            (session.first..last).find(|&i| session.bins[usize::from(i)].seconds != 0)
        else {
            return Ok(());
        };
        for percent in first + 1..last {
            let i = usize::from(percent);
            let sample = session.bins[i];
            if sample.seconds == 0 || sample.charge_mah == 0 {
                continue;
            }
            let baseline = reference.at(percent);
            let tier = tiers.partition_point(|x| x.0 <= percent) - 1;
            let ratio = self.ratio(reference, percent, tiers[tier].1);
            let learned = &mut self.bins[i];
            if let Ok(scale @ 100..=200) = ratio {
                let observed = (u64::from(sample.seconds) * 100 / u64::from(scale)) as u32;
                let time = bounded(baseline.seconds, learned.seconds, observed, 60);
                if time != 0 {
                    learned.seconds = time;
                }
            }
            let charge = bounded(
                baseline.charge_mah,
                learned.charge_mah,
                sample.charge_mah,
                40,
            );
            if charge != 0 {
                learned.charge_mah = charge;
            }
        }
        // The final interval at 99% is partial. Preserve the reference
        // charge delta so it can still bound the current at 98%.
        if last == 99 {
            let difference = reference.at(99).charge_mah - reference.at(98).charge_mah;
            if difference != 0 && reference.at(98).charge_mah != 0 {
                self.bins[99].charge_mah = self.bins[98].charge_mah.saturating_add(difference);
            }
        }
        Ok(())
    }
}
