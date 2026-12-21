//! PLL synthesis, escape divisor and the D-PHY transition timing bins.
//! linux: dsim_calc_pmsk, dsim_reg_set_clocks and dsim_reg_get_dphy_timing.
use crate::{Error, Invalid, Result, table::CYCLES};
const PLL: Error = Error::Invalid(Invalid::Pll);
const CLOCK: Error = Error::Invalid(Invalid::Clock);
/// Signed fractional D-PHY PLL parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pms {
    /// Input divider.
    pub p: u8,
    /// Feedback integer.
    pub m: u16,
    /// Binary output divider exponent.
    pub s: u8,
    /// Feedback fraction in units of 1/65536.
    pub k: i16,
}

impl Pms {
    /// Synthesize for this PLL's 3.3–6.6 GHz VCO and caller-supplied
    /// reference clock. Select the input divider near 13 MHz.
    pub fn calculate(input_hz: u32, mbps: u16) -> Result<Self> {
        let p = ((u64::from(input_hz) + 6_500_000) / 13_000_000).max(1);
        Self::with_divider(input_hz, mbps, u8::try_from(p).map_err(|_| PLL)?)
    }
    /// Fix the divider for boards with calibrated P or when hopping.
    pub fn with_divider(input_hz: u32, mbps: u16, p: u8) -> Result<Self> {
        if input_hz == 0 || !(1..=63).contains(&p) || !(80..=2500).contains(&mbps) {
            return Err(PLL);
        }
        let mut s = 0;
        let mut vco = u64::from(mbps) * 1_000_000;
        while vco < 3_300_000_000 && s < 6 {
            vco *= 2;
            s += 1;
        }
        if !(3_300_000_000..=6_600_000_000).contains(&vco) {
            return Err(PLL);
        }
        // Round once at Q16 precision. Carry a rounded fraction of
        // 1/2 into M to place K in the signed 16-bit range.
        let div = u64::from(input_hz) * 2;
        let feedback = (vco * u64::from(p) * 65536 + div / 2) / div;
        let m = u16::try_from((feedback + 32768) >> 16).map_err(|_| PLL)?;
        let bytes = feedback.to_le_bytes();
        let k = i16::from_le_bytes([bytes[0], bytes[1]]);
        let pll = Self { p, m, s, k };
        pll.validate()?;
        Ok(pll)
    }
    /// Check the supported divider ranges for CAL 9865.
    pub fn validate(self) -> Result<()> {
        if !(1..=63).contains(&self.p) || !(64..=1023).contains(&self.m) || self.s > 6 {
            return Err(PLL);
        }
        Ok(())
    }
    /// Actual output rate rounded to the nearest Hz.
    pub fn rate(self, input_hz: u32) -> Result<u64> {
        self.validate()?;
        if input_hz == 0 {
            return Err(PLL);
        }
        let feedback =
            u64::try_from((i64::from(self.m) << 16) + i64::from(self.k)).map_err(|_| PLL)?;
        let d = u64::from(self.p) << (16 + self.s);
        Ok((2 * u64::from(input_hz) * feedback + d / 2) / d)
    }
}
/// D-PHY spread spectrum and analog settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dither {
    /// Modulation frequency.
    pub mfr: u8,
    /// Modulation ratio.
    pub mrr: u8,
    /// Loop filter selection.
    pub filter: u8,
    /// Charge pump.
    pub icp: u8,
    /// Disable automatic frequency control.
    pub afc_disable: bool,
    /// External AFC setting.
    pub extafc: u8,
    /// Frequency range.
    pub fsel: bool,
    /// Resistor setting.
    pub rsel: u8,
    /// Feedback enable.
    pub feed: bool,
    /// Suppress PLL output.
    pub mask_output: bool,
}

impl Dither {
    pub(crate) fn words(self) -> Result<[u32; 4]> {
        if self.mrr > 63 || self.filter > 3 || self.icp > 3 || self.extafc > 31 || self.rsel > 15 {
            return Err(PLL);
        }
        Ok([
            u32::from(self.feed) << 12 | u32::from(self.mask_output) << 13,
            u32::from(self.mfr) | u32::from(self.mrr) << 8,
            u32::from(self.afc_disable) << 8
                | u32::from(self.extafc)
                | u32::from(self.fsel) << 10
                | u32::from(self.rsel) << 12
                | 1 << 11,
            u32::from(self.filter) | u32::from(self.icp) << 4,
        ])
    }
}
/// Lane and escape clocks in MHz and the programmed PLL parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock {
    /// High-speed bit rate per lane in Mbps.
    pub mbps: u16,
    /// Maximum escape rate in MHz.
    pub escape: u8,
    /// Fractional PLL programming.
    pub pll: Pms,
    /// Optional modulation.
    pub dither: Option<Dither>,
}

impl Clock {
    /// Use explicit PLL parameters without spread spectrum.
    pub const fn new(mbps: u16, escape: u8, pll: Pms) -> Self {
        Self {
            mbps,
            escape,
            pll,
            dither: None,
        }
    }
    /// Use an externally supplied reference frequency.
    pub fn calculate(input_hz: u32, mbps: u16, escape: u8) -> Result<Self> {
        let cfg = Self::new(mbps, escape, Pms::calculate(input_hz, mbps)?);
        cfg.validate()?;
        Ok(cfg)
    }
    /// Validate all programmable settings before touching the PHY.
    pub fn validate(self) -> Result<()> {
        self.pll.validate()?;
        if let Some(d) = self.dither {
            d.words()?;
        }
        escape(self.mbps, self.escape)?;
        Ok(())
    }
}
/// Return the escape prescaler and resulting frequency in whole MHz.
/// The link derives its escape clock from the HS bit clock divided by 16.
pub fn escape(mbps: u16, limit: u8) -> Result<(u8, u8)> {
    if !(80..=2500).contains(&mbps) || !(7..=20).contains(&limit) {
        return Err(CLOCK);
    }
    let word = mbps / 16;
    let cap = u16::from(limit);
    let mut divider = (word / cap).max(1);
    if word / divider > cap {
        divider += 1;
    }
    let actual = word / divider;
    if actual < 7 {
        return Err(CLOCK);
    }
    Ok((
        u8::try_from(divider).map_err(|_| CLOCK)?,
        u8::try_from(actual).map_err(|_| CLOCK)?,
    ))
}
/// Index into the characterized D-PHY table in 10 Mbps increments.
pub const fn index(mbps: u16) -> Option<usize> {
    if mbps < 80 || mbps > 2500 {
        return None;
    }
    Some(((mbps - 80).div_ceil(10)) as usize)
}
/// Clock prepare/zero/post/trail, data prepare/zero/trail, LPX and HS exit.
pub fn cycles(mbps: u16) -> Result<[u8; 9]> {
    Ok(CYCLES[index(mbps).ok_or(CLOCK)?])
}
/// TIME_CON0 through TIME_CON4 for the clock lane or a data lane.
pub fn timing(mbps: u16, esc: u8, clock_lane: bool) -> Result<[u32; 5]> {
    if !(7..=20).contains(&esc) {
        return Err(CLOCK);
    }
    let [cp, cz, post, ct, hp, hz, ht, lpx, exit] = cycles(mbps)?.map(u32::from);
    Ok([
        u32::from(mbps < 1500) << 12 | lpx << 4,
        if clock_lane {
            cz << 8 | cp
        } else {
            hz << 8 | hp
        },
        exit << 8 | if clock_lane { ct } else { ht },
        if clock_lane { post } else { 3 << 4 },
        u32::from(esc) * 25,
    ])
}
