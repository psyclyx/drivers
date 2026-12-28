//! From nominal power figures to milliamperes at every pair of corners.
use crate::{Invalid, Result};
/// Supply corners the ledger tells apart.
pub const CORNERS: usize = 9;
/// Corner whose figures the rows state.
const NOMINAL: usize = 4;
/// Lowest corner a running clock is counted at.
pub(crate) const FLOOR: usize = 1;
/// RPMh levels of the corners, `LOW_SVS_D1` to `TURBO_L1`.
/// linux: mmrm_clk_rsrc_mgr.h mmrm_sw_vdd_corner.
pub const LEVELS: [u16; CORNERS] = [56, 64, 128, 192, 256, 320, 384, 400, 416];

/// Scale of one supply corner. The figures are 16.16 fixed point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Corner {
    /// Supply voltage.
    pub volt: u32,
    /// Dynamic power relative to nominal, at an equal rate.
    pub dynamic: u32,
    /// Leakage relative to nominal.
    pub leakage: u32,
}
/// A 16.16 figure cut to hundredths, which is all the vendor driver keeps.
/// linux: mmrm_clk_rsrc_mgr_sw.c Q16_INT, Q16_FRAC and FP.
pub(crate) const fn hundredths(raw: u32) -> u64 {
    let cents = ((raw as u64 & 0xffff) * 100) >> 16;
    (raw as u64 & !0xffff) + (cents << 16) / 100
}
const fn product(a: u64, b: u64) -> u64 {
    (a * b) >> 16
}
/// Nearest whole number, except that a fraction one step below a half
/// already rounds up.
/// linux: mmrm_fixedpoint.h fp_round().
pub(crate) const fn round(a: u64) -> u64 {
    (a >> 16) + (a & 0xffff >= 0x7fff) as u64
}
/// Rate and draw of one clock at every corner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    hz: [u32; CORNERS],
    top: u32,
    base: usize,
    draw: [[u16; CORNERS]; CORNERS],
}
/// The corner a level is counted at.
/// linux: mmrm_sw_get_req_level().
fn corner(level: u16) -> Result<usize> {
    if level > LEVELS[CORNERS - 1] {
        return Err(Invalid::Corner.into());
    }
    let level = level.max(LEVELS[FLOOR]);
    let found = LEVELS.iter().position(|&l| l == level);
    found.ok_or(Invalid::Corner.into())
}
impl Profile {
    /// Work out a clock from its power figures and its rates with the level
    /// each needs, slowest first. These are the rates the clock provider
    /// offers and the corners it votes for.
    /// linux: mmrm_sw_update_freq(), mmrm_sw_update_curr().
    pub fn new(
        dynamic: u32,
        leakage: u32,
        corners: &[Corner; CORNERS],
        rates: &[(u32, u16)],
    ) -> Result<Self> {
        let bad = Err(Invalid::Rates.into());
        let (Some(&(first, level)), Some(&(last, _))) = (rates.first(), rates.last()) else {
            return bad;
        };
        if first == 0
            || rates
                .windows(2)
                .any(|w| w[0].0 >= w[1].0 || w[0].1 > w[1].1)
        {
            return bad;
        }
        let base = corner(level)?;
        let mut hz = [first; CORNERS];
        // The slowest rate stands in where a corner has none of its own.
        for &(rate, level) in &rates[1..] {
            hz[corner(level)?..].fill(rate);
        }
        let mut draw = [[0; CORNERS]; CORNERS];
        for (i, row) in draw.iter_mut().enumerate() {
            let active = (hundredths(dynamic) * u64::from(hz[i])) >> 16;
            let active = (active << 16) / u64::from(hz[NOMINAL]);
            let power = product(active, hundredths(corners[i].dynamic))
                + product(hundredths(leakage), hundredths(corners[i].leakage));
            for (cell, c) in row.iter_mut().zip(corners) {
                let volt = hundredths(c.volt);
                if volt == 0 {
                    return Err(Invalid::Corner.into());
                }
                let ma = round((power << 16) / volt);
                *cell = u16::try_from(ma).map_err(|_| Invalid::Rates)?;
            }
        }
        Ok(Self {
            hz,
            top: last,
            base,
            draw,
        })
    }
    /// Highest rate at one corner.
    pub const fn rate(&self, corner: usize) -> u32 {
        self.hz[corner]
    }
    /// Milliamperes one block draws from a rail at `rail` while its clock
    /// needs only `need`.
    pub const fn current(&self, need: usize, rail: usize) -> u32 {
        self.draw[need][rail] as u32
    }
    /// The corner a rate needs. Rates above the last run at the last.
    pub(crate) fn need(&self, hz: u32) -> usize {
        let hz = hz.min(self.top);
        let found = self.hz[FLOOR..].iter().position(|&r| r >= hz);
        self.base.max(FLOOR + found.unwrap_or(CORNERS - 1 - FLOOR))
    }
}
