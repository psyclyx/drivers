//! Integer PLL and ratio arithmetic. linux: cal-if/ra.c,
//! ra_get_pll, ra_set_div_rate, and vclk.c, get_lut.
use crate::{Step, regs};
/// Read a 4312 RPLL or 4702 TPLL. Both use integer M/P/S. A disabled
/// PLL can be bypassed or have no live source.
#[inline]
pub const fn pll_rate(osc: u32, word: u32) -> Option<u64> {
    if osc == 0 {
        return None;
    }
    if word & regs::PLL_ENABLE == 0 {
        return if word & regs::PLL_MUX_SEL == 0 {
            Some(osc as u64)
        } else {
            None
        };
    }
    let m = (word >> 16) & 0x3ff;
    let p = (word >> 8) & 0x3f;
    let s = word & 7;
    if m == 0 || p == 0 {
        return None;
    }
    Some((osc as u64 * m as u64) / ((p << s) as u64))
}
/// Choose a divider within the range 1..=max. With a minimum
/// request choose the slowest clock meeting that minimum. Otherwise
/// choose the nearest rate, preferring the faster clock on ties.
pub fn divider(parent: u64, hz: u64, max: u16, minimum: bool) -> Option<u16> {
    if hz == 0 || parent == 0 || max == 0 {
        return None;
    }
    let q = parent / hz;
    if q == 0 {
        return (!minimum).then_some(1);
    }
    if q >= u64::from(max) {
        return Some(max);
    }
    let use_slower = !minimum && parent / q - hz > hz - parent / (q + 1);
    Some(q as u16 + u16::from(use_slower))
}
/// Linux chooses the first nominal rate no higher than the requested
/// rate in a descending table.
#[inline]
pub fn lookup(steps: &[Step], hz: u64) -> Option<Step> {
    steps.iter().find(|s| u64::from(s.nominal) <= hz).copied()
}
/// Hardware gating and manual request status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Channel {
    /// Hardware controls the request.
    pub automatic: bool,
    /// Manual clock request.
    pub requested: bool,
    /// Ignore a forced power-management request.
    pub ignore_force: bool,
}
impl Channel {
    /// QCH_CON configuration flags, independent of other fields.
    pub const fn decode(word: u32) -> Self {
        Self {
            automatic: word & regs::ENABLE != 0,
            requested: word & regs::CLOCK_REQ != 0,
            ignore_force: word & regs::IGNORE_FORCE_PM_EN != 0,
        }
    }
}
