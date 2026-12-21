//! Root generator counters and fractional PLL math.
use crate::{
    Error, Fault, Invalid, Result,
    regs::DUAL_EDGE,
    tree::{Frequency, Inputs, Mode, Pll, Root},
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
        let factor = (u64::from(hz) << 16).div_ceil(u64::from(Inputs::XO));
        let candidate = Self {
            l: (factor >> 16) as u32,
            alpha: factor as u16,
        };
        candidate.rate()?;
        Ok(candidate)
    }
}
impl Pll {
    /// Validate the programmable VCO range before changing the multiplier.
    pub fn multiplier(self, hz: u32) -> Result<Multiplier> {
        let min = if self.agera {
            600_000_000
        } else if self.vote.is_some() {
            125_000_000
        } else {
            249_600_000
        };
        let max = if self.agera {
            3_300_000_000
        } else {
            2_000_000_000
        };
        if !self.variable || !(min..=max).contains(&hz) {
            return Err(BAD);
        }
        Multiplier::for_rate(hz)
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

impl Root {
    /// Table clocks select the first supported rate meeting the minimum.
    /// Byte clocks use the largest half-integer divisor meeting the request.
    /// Pixel clocks require a supported ratio within the PHY's 100 kHz
    /// tolerance. The PHY input must already be running.
    pub fn select(self, hz: u32, inputs: Inputs) -> Result<Frequency> {
        if hz == 0 {
            return Err(BAD);
        }
        match self.mode {
            Mode::Table => self.rates.iter().copied().find(|r| r.hz >= hz).ok_or(BAD),
            Mode::Byte => {
                let source = inputs.rate(crate::tree::Input::Byte)?;
                if source < hz {
                    return Err(BAD);
                }
                let div = (u64::from(source) * 2 / u64::from(hz)).min(32);
                let mut f = Frequency::new(0, 1, (div - 1) as u8, 0, 0);
                f.hz = f.output(source)?;
                Ok(f)
            }
            Mode::Pixel => {
                let source = inputs.rate(crate::tree::Input::Dsi)?;
                for (m, n) in [(3, 8), (2, 9), (4, 9), (1, 1), (2, 3)] {
                    let expected = u64::from(hz) * u64::from(n) / u64::from(m);
                    if expected.abs_diff(u64::from(source)) <= 100_000 {
                        let mut f = Frequency::new(0, 1, 1, m, n);
                        f.hz = f.output(source)?;
                        return Ok(f);
                    }
                }
                Err(BAD)
            }
        }
    }
}
