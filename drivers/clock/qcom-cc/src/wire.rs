//! Root generator counters and fractional PLL math.
use crate::{
    Error, Fault, Invalid, Result,
    regs::DUAL_EDGE,
    tree::{Frequency, Inputs, Layout, Mode, Pll, Root},
};
const BAD: Error = Error::Invalid(Invalid::Rate);
/// 16-bit alpha PLL factor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Multiplier {
    /// Integer multiplier.
    pub l: u32,
    /// Fraction.
    pub alpha: u16,
}

impl Multiplier {
    /// Output frequency in hertz at the Holi reference rate.
    pub fn rate(self) -> Result<u32> {
        let n = (u64::from(self.l) << 16) | u64::from(self.alpha);
        u32::try_from(n.checked_mul(u64::from(Inputs::XO)).ok_or(BAD)? >> 16).map_err(|_| BAD)
    }
    /// Round up at 1/65536 of the reference frequency.
    pub fn for_rate(hz: u32) -> Result<Self> {
        if hz == 0 {
            return Err(BAD);
        }
        Self::split((u64::from(hz) << 16).div_ceil(u64::from(Inputs::XO)))
    }
    /// Round down, as the SM8850 kernel does. The error stays below 293 Hz.
    /// linux: alpha_pll_round_rate().
    pub fn below(hz: u32) -> Result<Self> {
        if hz < Inputs::XO {
            return Err(BAD);
        }
        Self::split((u64::from(hz) << 16) / u64::from(Inputs::XO))
    }
    fn split(factor: u64) -> Result<Self> {
        let candidate = Self {
            l: (factor >> 16) as u32,
            alpha: factor as u16,
        };
        candidate.rate()?;
        Ok(candidate)
    }
}
impl Layout {
    /// One of the canoe types, which share mode and state registers.
    pub const fn evo(self) -> bool {
        matches!(self, Self::Taycan(_) | Self::Rivian(_) | Self::Pongo(_))
    }
}
impl Pll {
    /// Sleep clock rate the Pongo PLL multiplies, from the phone's device
    /// tree.
    pub const SLEEP: u32 = 32_000;
    /// Validate the programmable VCO range before changing the multiplier.
    pub fn multiplier(self, hz: u32) -> Result<Multiplier> {
        let range = match self.layout {
            Layout::Agera => 600_000_000..=3_300_000_000,
            Layout::Fabia if self.vote.is_some() => 125_000_000..=2_000_000_000,
            Layout::Fabia => 249_600_000..=2_000_000_000,
            Layout::Taycan(_) => 249_600_000..=2_500_000_000,
            Layout::Rivian(_) | Layout::Pongo(_) => return Err(BAD),
        };
        if !self.variable || !range.contains(&hz) {
            return Err(BAD);
        }
        if self.layout.evo() {
            Multiplier::below(hz)
        } else {
            Multiplier::for_rate(hz)
        }
    }
    /// Is a new multiplier needed to get from one rate to another? Holi
    /// also corrects a rate that is only slightly low.
    pub(crate) const fn moves(self, current: u32, new: u32) -> bool {
        !self.layout.evo() && current < new || current.abs_diff(new) > 500
    }
}
/// Packed MND registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counters {
    /// Numerator.
    pub m: u32,
    /// Inverted N minus M.
    pub n: u32,
    /// Inverted twice the high time.
    pub d: u32,
}

/// Valid counter mask.
pub const fn mask(width: u8) -> Result<u32> {
    if width == 0 || width > 16 {
        return Err(BAD);
    }
    Ok((1 << width) - 1)
}
impl Frequency {
    /// Source and divider fields for CFG_RCGR.
    pub const fn config(self) -> Result<u32> {
        if self.sel > 7 || self.hid > 31 || (self.m == 0) != (self.n == 0) || self.m > self.n {
            return Err(BAD);
        }
        let mode = if self.m == 0 || self.m == self.n {
            0
        } else {
            DUAL_EDGE
        };
        Ok(mode | (self.sel as u32) << 8 | self.hid as u32)
    }
    /// Encode a duty ratio without overflowing the MND fields. Keep D
    /// between M and twice N minus twice M, as required by RCG2.
    pub fn counters(self, width: u8, high: u16, total: u16) -> Result<Option<Counters>> {
        self.config()?;
        if high == 0 || high >= total {
            return Err(BAD);
        }
        if self.m == self.n {
            return Ok(None);
        }
        let mask = mask(width)?;
        let m = u32::from(self.m);
        let n = u32::from(self.n);
        let upper = (2 * (n - m)).min(mask);
        if n > mask || upper < m {
            return Err(BAD);
        }
        let twice = (u64::from(n) * 2 * u64::from(high) + u64::from(total) / 2) / u64::from(total);
        let d = (twice as u32).clamp(m, upper);
        Ok(Some(Counters {
            m,
            n: !(n - m) & mask,
            d: !d & mask,
        }))
    }
    /// The counters of a stream clock above two thirds of its source, where
    /// no duty cycle satisfies the RCG2 interval and Linux settles for the
    /// upper bound.
    /// linux: __clk_rcg2_configure().
    fn steep(self, width: u8) -> Result<Option<Counters>> {
        let mask = mask(width)?;
        let (m, n) = (u32::from(self.m), u32::from(self.n));
        if n > mask || m >= n {
            return Err(BAD);
        }
        Ok(Some(Counters {
            m,
            n: !(n - m) & mask,
            d: !(2 * (n - m)) & mask,
        }))
    }
    /// Compute output from a source frequency. HID zero bypasses the divider.
    pub fn output(self, parent: u32) -> Result<u32> {
        self.config()?;
        let mut hz = u64::from(parent) * 2 / (u64::from(self.hid) + 1).max(2);
        if self.n != 0 {
            hz = hz * u64::from(self.m) / u64::from(self.n);
        }
        if hz == 0 {
            return Err(BAD);
        }
        Ok(hz as u32)
    }
    /// Minimum parent frequency for a propagated rate.
    pub fn parent_rate(self) -> Result<u32> {
        self.config()?;
        let mut hz = u64::from(self.hz) * (u64::from(self.hid) + 1).max(2);
        if self.n != 0 {
            hz = (hz * u64::from(self.n)).div_ceil(u64::from(self.m));
        }
        u32::try_from(hz.div_ceil(2)).map_err(|_| BAD)
    }
    /// Decode a programmed root or one DFS performance level.
    pub fn decode(parent: u32, width: u8, cfg: u32, m: u32, n: u32) -> Result<Self> {
        let (m, n) = if cfg & 0x3000 == 0 {
            (0, 0)
        } else {
            if cfg & 0x3000 != DUAL_EDGE {
                return Err(Error::Device(Fault::Ratio));
            }
            let mask = mask(width)?;
            let m = m & mask;
            let n = (!n & mask) + m;
            if m == 0 || n > mask {
                return Err(Error::Device(Fault::Ratio));
            }
            (m as u16, n as u16)
        };
        let mut f = Self::new(0, ((cfg >> 8) & 7) as u8, (cfg & 31) as u8, m, n);
        f.hz = f.output(parent)?;
        Ok(f)
    }
}
// linux: drivers/clk/qcom/common.c qcom_find_freq_floor. The ordinary
// RCG2 operations round up, as noted by msm_set_clock_rate_for_bus_mode
// in drivers/mmc/host/sdhci-msm.c.
pub(crate) fn floor(rates: &[Frequency], max_hz: u32) -> Result<u32> {
    rates
        .iter()
        .rev()
        .find(|r| r.hz <= max_hz)
        .map(|r| r.hz)
        .ok_or(BAD)
}

/// The fraction nearest `num / den` whose terms fit the counter.
/// linux: lib/math/rational.c rational_best_approximation().
pub fn ratio(num: u32, den: u32, max: u16) -> Option<(u16, u16)> {
    let max = u64::from(max);
    let (mut n, mut d) = (u64::from(num), u64::from(den));
    let (mut n0, mut d0, mut n1, mut d1) = (0u64, 1u64, 1u64, 0u64);
    // Euclid's algorithm on 32-bit terms ends well within this many steps.
    for _ in 0..48 {
        if d == 0 {
            break;
        }
        let a = n / d;
        (n, d) = (d, n % d);
        let (n2, d2) = (n0 + a * n1, d0 + a * d1);
        if n2 > max || d2 > max {
            // The last whole step does not fit. Take the largest that does
            // if it is nearer than the convergent before it.
            let bound = |room: u64, step: u64| room.checked_div(step).unwrap_or(u64::MAX);
            let t = bound(max - d0, d1).min(bound(max - n0, n1));
            if d1 == 0 || 2 * t > a || 2 * t == a && d0 * n > d1 * d {
                (n1, d1) = (n0 + t * n1, d0 + t * d1);
            }
            break;
        }
        (n0, d0, n1, d1) = (n1, d1, n2, d2);
    }
    if n1 == 0 || d1 == 0 {
        None
    } else {
        Some((n1 as u16, d1 as u16))
    }
}

impl Root {
    /// Counter values for a frequency of this root.
    pub fn counters(self, f: Frequency, high: u16, total: u16) -> Result<Option<Counters>> {
        if self.mode == Mode::Dp && 3 * u32::from(f.m) > 2 * u32::from(f.n) {
            return f.steep(self.mnd);
        }
        f.counters(self.mnd, high, total)
    }
    /// Table clocks select the first supported rate meeting the minimum.
    /// Byte clocks use the largest half-integer divisor meeting the request.
    /// Pixel clocks require a supported ratio within the PHY's 100 kHz
    /// tolerance. The PHY input must already be running.
    pub fn select(self, hz: u32, inputs: Inputs) -> Result<Frequency> {
        self.select_from(hz, 1, inputs)
    }
    /// [`Self::select`] on the input the consumer chose. Table clocks
    /// choose their own. DisplayPort clocks take the nearest ratio, which
    /// may be slightly below the request.
    pub fn select_from(self, hz: u32, sel: u8, inputs: Inputs) -> Result<Frequency> {
        if hz == 0 {
            return Err(BAD);
        }
        if self.mode == Mode::Table {
            return self.rates.iter().copied().find(|r| r.hz >= hz).ok_or(BAD);
        }
        let crate::tree::Source::Input(input) = self.parent(sel)? else {
            return Err(Error::Device(Fault::Parent));
        };
        let source = inputs.rate(input)?;
        match self.mode {
            Mode::Table | Mode::Dp => {
                let max = mask(self.mnd)? as u16;
                let (n, m) = ratio(source, hz, max).ok_or(BAD)?;
                if m > n {
                    return Err(BAD);
                }
                let (m, n) = if m == n { (0, 0) } else { (m, n) };
                let mut f = Frequency::new(0, sel, 1, m, n);
                f.hz = f.output(source)?;
                Ok(f)
            }
            Mode::Byte => {
                if source < hz {
                    return Err(BAD);
                }
                let div = (u64::from(source) * 2 / u64::from(hz)).min(32);
                let mut f = Frequency::new(0, sel, (div - 1) as u8, 0, 0);
                f.hz = f.output(source)?;
                Ok(f)
            }
            Mode::Pixel => {
                for (m, n) in [(3, 8), (2, 9), (4, 9), (1, 1), (2, 3)] {
                    let expected = u64::from(hz) * u64::from(n) / u64::from(m);
                    if expected.abs_diff(u64::from(source)) <= 100_000 {
                        let mut f = Frequency::new(0, sel, 1, m, n);
                        f.hz = f.output(source)?;
                        return Ok(f);
                    }
                }
                Err(BAD)
            }
        }
    }
}
