//! Clock compensation, resource bounds and event periods.
use crate::{
    Invalid, Result,
    regs::{
        EXYNOS_MCT_DIVCHG_ACK, EXYNOS_MCT_INT_CSTAT, MAX_CYCLES, MCT_DIV_REQ_BIT, MCT_NR_COMPS,
        MIN_CYCLES, STRIDE,
    },
};
/// Divided oscillator and RTC compensation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rate {
    /// Counter and comparator clock.
    pub hz: u32,
    /// Maximum oscillator cycles per RTC tick.
    pub incr: u32,
    /// Fractional adjustment in hundredths.
    pub compensate: u8,
    /// Divider command.
    pub cfg: u32,
}

impl Rate {
    /// linux: exynos_mct_set_compensation, exynos_mct_frc_start.
    pub fn new(fin_hz: u32, rtc_hz: u32, div: u16) -> Result<Self> {
        if !(1..=256).contains(&div) || rtc_hz == 0 {
            return Err(Invalid::Clock.into());
        }
        let hz = fin_hz / u32::from(div);
        if hz == 0 || hz.div_ceil(rtc_hz) == u32::MAX {
            return Err(Invalid::Clock.into());
        }
        let milli = u64::from(hz) * 1000 / u64::from(rtc_hz);
        let fraction = ((milli + 5) / 10 % 100) as u8;
        let compensate = if fraction == 0 { 0 } else { 100 - fraction };
        Ok(Self {
            hz,
            incr: hz.div_ceil(rtc_hz),
            compensate,
            cfg: (1 << MCT_DIV_REQ_BIT) | (u32::from(div) - 1),
        })
    }
    /// Convert a relative time to cycles. Round up and reject unsupported
    /// hardware deltas, rather than silently extending a near deadline.
    pub fn cycles(self, ns: u64) -> Result<u32> {
        let ticks = hw::time::ns_to_ticks(ns, self.hz);
        let n = u32::try_from(ticks).map_err(|_| Invalid::Period)?;
        period(n)
    }
    /// Whole cycles per periodic tick at the requested rate.
    pub fn periodic(self, hz: u32) -> Result<u32> {
        period(self.hz.checked_div(hz).ok_or(Invalid::Period)?)
    }
}
/// Clock event limits, exynos_mct_starting_cpu.
pub const fn period(n: u32) -> Result<u32> {
    if n < MIN_CYCLES || n > MAX_CYCLES {
        return Err(crate::Error::Invalid(Invalid::Period));
    }
    Ok(n)
}
/// Minimum aperture that contains the global registers and every
/// requested comparator, even for a sparse allocation.
pub const fn required_span(owned: u16) -> Option<usize> {
    if owned >> MCT_NR_COMPS != 0 {
        return None;
    }
    if owned == 0 {
        return Some(EXYNOS_MCT_DIVCHG_ACK.offset + 4);
    }
    let last = 15 - owned.leading_zeros() as usize;
    Some(EXYNOS_MCT_INT_CSTAT.offset + last * STRIDE + 4)
}
/// Clock event reload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// Fire once.
    Once,
    /// Repeat at a fixed interval.
    Periodic,
}
