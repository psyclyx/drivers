//! Source clock search and duty quantization.
//! linux: drivers/pwm/pwm-qti-lpg.c, __qpnp_lpg_calc_pwm_period,
//! __qpnp_lpg_calc_pwm_duty and qpnp_lpg_set_ramp_config.
use crate::{
    Invalid, Result,
    regs::{
        LPG_LUT_COUNT_MAX, PATTERN_EN_PAUSE_HI, PATTERN_EN_PAUSE_LO, PATTERN_RAMP_LO_TO_HI,
        PATTERN_RAMP_TOGGLE, PATTERN_REPEAT, PWM_CLK_FREQ_SEL_MASK, PWM_FREQ_EXPONENT_MASK,
        PWM_FREQ_PREDIV_MASK, PWM_SIZE_MASK, PWM_SIZE_PWM_MASK, SUBTYPE_PWM,
    },
};
use pwm::{Pattern, Pulse};
/// Reference sources, indexed by selector minus one.
pub const SOURCES: [u32; 3] = [1024, 32_768, 19_200_000];
/// Predivisors by selector.
pub const PRE_DIV: [u8; 4] = [1, 3, 5, 6];
/// A validated clock tuple. Internal fields are hardware selectors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock {
    bits: u8,
    source: u8,
    pre: u8,
    exp: u8,
}
impl Clock {
    /// Search all 192 representable clocks. Compare complete periods to
    /// avoid truncating the 19.2 MHz clock to 52 ns before multiplication.
    /// Break ties in favor of greater duty precision, then faster sources.
    pub fn nearest(period_ns: u64) -> Result<Self> {
        if period_ns == 0 {
            return Err(Invalid::Signal.into());
        }
        let mut best = Self {
            bits: 9,
            source: 3,
            pre: 0,
            exp: 0,
        };
        let mut delta = u64::MAX;
        for bits in [9, 6] {
            for source in [3, 2, 1] {
                for pre in 0..4 {
                    for exp in 0..8 {
                        let candidate = Self {
                            bits,
                            source,
                            pre,
                            exp,
                        };
                        let diff = period_ns.abs_diff(candidate.period_ns());
                        if diff < delta {
                            best = candidate;
                            delta = diff;
                        }
                    }
                }
            }
        }
        Ok(best)
    }
    /// PWM resolution in bits.
    pub const fn bits(self) -> u8 {
        self.bits
    }
    /// Source frequency in Hz.
    pub const fn hz(self) -> u32 {
        SOURCES[self.source as usize - 1]
    }
    /// Source clock cycles per PWM tick.
    pub const fn divisor(self) -> u16 {
        (PRE_DIV[self.pre as usize] as u16) << self.exp
    }
    /// Period rounded to the nearest ns.
    pub const fn period_ns(self) -> u64 {
        let cycles = (self.divisor() as u64) << self.bits;
        let hz = self.hz() as u64;
        (cycles * 1_000_000_000 + hz / 2) / hz
    }
    /// Mask for the layout-specific size selector.
    pub const fn size_mask(subtype: u8) -> u8 {
        if subtype == SUBTYPE_PWM {
            PWM_SIZE_PWM_MASK
        } else {
            PWM_SIZE_MASK
        }
    }
    /// SIZE_CLK and FREQ_PREDIV_CLK bits.
    pub const fn encode(self, subtype: u8) -> [u8; 2] {
        let size = if self.bits == 9 {
            Self::size_mask(subtype)
        } else {
            0
        };
        [size | self.source, (self.pre << 5) | self.exp]
    }
    /// Read back hardware settings, ignoring reserved bits.
    pub const fn decode(subtype: u8, size: u8, div: u8) -> Option<Self> {
        let source = size & PWM_CLK_FREQ_SEL_MASK;
        if source == 0 {
            return None;
        }
        let bits = if size & Self::size_mask(subtype) != 0 {
            9
        } else {
            6
        };
        Some(Self {
            bits,
            source,
            pre: (div & PWM_FREQ_PREDIV_MASK) >> 5,
            exp: div & PWM_FREQ_EXPONENT_MASK,
        })
    }
    /// Quantize the requested duty ratio, saturating 100 percent.
    pub fn duty(self, p: Pulse) -> Result<u16> {
        let ticks = 1u16 << self.bits;
        Ok(p.active(ticks).ok_or(Invalid::Signal)?.min(ticks - 1))
    }
    /// LUT code for one percentage.
    pub fn entry(self, percent: u8) -> Result<u16> {
        if percent > 100 {
            return Err(Invalid::Signal.into());
        }
        let ticks = 1u16 << self.bits;
        Ok((u16::from(percent) * ticks / 100).min(ticks - 1))
    }
}
/// On-chip ramp configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ramp {
    /// First LUT index.
    pub low: u8,
    /// Last LUT index.
    pub high: u8,
    /// Time per entry.
    pub step_ms: u16,
    /// Additional low endpoint periods.
    pub pause_low: u8,
    /// Additional high endpoint periods.
    pub pause_high: u8,
    /// PATTERN_CONFIG bits.
    pub control: u8,
}

impl Ramp {
    /// Bound and encode an inclusive range in the hardware LUT.
    pub fn new(low: u8, pattern: Pattern<'_>) -> Result<Self> {
        let len = pattern.percent.len();
        if len > usize::from(LPG_LUT_COUNT_MAX.saturating_sub(low)) {
            return Err(Invalid::Space.into());
        }
        if !pattern.valid() {
            return Err(Invalid::Signal.into());
        }
        let mut control = 0;
        if !pattern.descending {
            control |= PATTERN_RAMP_LO_TO_HI;
        }
        if pattern.alternate {
            control |= PATTERN_RAMP_TOGGLE;
        }
        if pattern.repeat {
            control |= PATTERN_REPEAT;
        }
        if pattern.pause_low != 0 {
            control |= PATTERN_EN_PAUSE_LO;
        }
        if pattern.pause_high != 0 {
            control |= PATTERN_EN_PAUSE_HI;
        }
        Ok(Self {
            low,
            high: low + len as u8 - 1,
            step_ms: pattern.step_ms,
            pause_low: pattern.pause_low,
            pause_high: pattern.pause_high,
            control,
        })
    }
    /// True when the ramp reads a given LUT entry.
    pub const fn contains(self, index: u8) -> bool {
        index >= self.low && index <= self.high
    }
}
