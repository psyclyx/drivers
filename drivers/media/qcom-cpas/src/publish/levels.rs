//! Dynamic AHB levels. linux: cam_cpas_util_get_ahb_level in
//! cam_cpas_hw.c and enum cam_vote_level in cam_soc_util.h.
use crate::{Invalid, Result};

/// Client OPP frequencies and the platform's map from voltage corner
/// identifiers to CPAS levels. Tables are borrowed for lookup only.
#[derive(Clone, Copy, Debug)]
pub struct Dynamic<'a> {
    points: &'a [(u64, u32)],
    levels: &'a [(u32, u8)],
}

impl<'a> Dynamic<'a> {
    /// Use increasing (Hz, voltage corner) and (voltage corner, level)
    /// tables, with distinct keys. An unavailable OPP table is empty.
    pub fn new(points: &'a [(u64, u32)], levels: &'a [(u32, u8)]) -> Result<Self> {
        if points.first().is_some_and(|p| p.0 == 0)
            || points.windows(2).any(|w| w[0].0 >= w[1].0)
            || levels.windows(2).any(|w| w[0].0 >= w[1].0)
        {
            return Err(Invalid::Table.into());
        }
        Ok(Self { points, levels })
    }

    /// Select the first OPP at or above the requested frequency.
    /// Linux defaults to SVS for an unmapped corner and Turbo when no
    /// such OPP exists. Pass the resulting level to [super::Manager::prepare].
    #[must_use]
    pub fn level(&self, hz: u64) -> u8 {
        const SVS: u8 = 3;
        const TURBO: u8 = 7;
        let i = self.points.partition_point(|p| p.0 < hz);
        let Some(&(_, corner)) = self.points.get(i) else {
            return TURBO;
        };
        self.levels
            .binary_search_by_key(&corner, |m| m.0)
            .map_or(SVS, |j| self.levels[j].1)
    }
}
