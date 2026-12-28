//! Carrier synthesis in SPI bits.
//!
//! linux: oplus_ir_core.c oplus_ir_to_hw_data, append_pulse and
//! oplus_ir_spi.c ir_spi_file_write.
use crate::{Error, Invalid, Result};

/// Slowest accepted SPI clock. linux: SPI_FREQ_MIN is exclusive.
pub const CLOCK_MIN: u32 = 1_000_000;
/// Fastest accepted SPI clock. linux: SPI_FREQ_MAX is exclusive.
pub const CLOCK_MAX: u32 = 10_000_000;
/// Lowest carrier in hertz. linux: MIN_FREQUENCY.
pub const CARRIER_MIN: u32 = 20_000;
/// Highest carrier in hertz. linux: MAX_FREQUENCY.
pub const CARRIER_MAX: u32 = 60_000;
/// Lit for one third of each carrier period. linux: IR_DEFAULT_DUTY_CYCLE.
pub const DUTY: u32 = 3;
/// Entries in one pattern. linux: IR_PARAM_MAX_SIZE.
pub const MAX_PATTERN: usize = 256 * 1024;
/// Largest message in bytes. linux: SPI_IR_MAX_SIZE.
pub const MAX_SIZE: usize = 4096 * 1024 - 1;

/// Time units per microsecond. linux: IR_CALCUL_WAVE_GAIN.
const GAIN: u64 = 100_000;
/// linux: ONESECOND_X100000.
const SECOND: u64 = 1_000_000 * GAIN;
/// Dark bytes after the last entry. linux: spis_num.
const TAIL: usize = 8;

/// One carrier at one SPI clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Modulator {
    /// Length of one bit in units of 10 ps.
    bit: u64,
    /// Bits per carrier period.
    period: u32,
    /// Lit bits at the start of each period.
    lit: u32,
}

/// A finished image that starts at a byte boundary and ends dark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Burst<'a>(&'a [u8]);
impl<'a> Burst<'a> {
    /// The message bytes.
    pub const fn bytes(self) -> &'a [u8] {
        self.0
    }
}

impl Modulator {
    /// Fit the carrier to whole SPI bits. `duty` divides the period, two
    /// for one half and three for one third.
    pub const fn new(clock_hz: u32, carrier_hz: u32, duty: u32) -> Result<Self> {
        if clock_hz < CLOCK_MIN || clock_hz > CLOCK_MAX {
            return Err(Error::Invalid(Invalid::Clock));
        }
        if carrier_hz < CARRIER_MIN || carrier_hz > CARRIER_MAX {
            return Err(Error::Invalid(Invalid::Carrier));
        }
        // The shortest period has 17 bits, so some bit is always lit.
        if duty < 2 || duty > 16 {
            return Err(Error::Invalid(Invalid::Duty));
        }
        let bit = SECOND / clock_hz as u64;
        let ratio = SECOND / carrier_hz as u64 * GAIN / bit;
        let period = ((ratio + GAIN / 2) / GAIN) as u32;
        Ok(Self {
            bit,
            period,
            lit: period / duty,
        })
    }
    /// Bits per carrier period and how many of them are lit.
    pub const fn carrier(self) -> (u32, u32) {
        (self.period, self.lit)
    }
    /// Image size in bytes for a pattern of alternating mark and space
    /// times in microseconds, starting with a mark.
    pub fn size(self, pattern: &[u32]) -> Result<usize> {
        if pattern.is_empty() || pattern.len() > MAX_PATTERN {
            return Err(Error::Invalid(Invalid::Pattern));
        }
        // No overflow: 2^18 entries below 2^32.
        let total: u64 = pattern.iter().map(|t| u64::from(*t)).sum();
        // One microsecond is at least one bit.
        if total > 8 * MAX_SIZE as u64 {
            return Err(Error::Invalid(Invalid::Long));
        }
        let size = (total * GAIN / self.bit) as usize / 8 + TAIL;
        if size > MAX_SIZE {
            return Err(Error::Invalid(Invalid::Long));
        }
        Ok(size)
    }
    /// Write the image to the front of `buffer`. Marks hold whole carrier
    /// periods. The remainder of a mark extends the following space, so
    /// errors do not add up over a pattern.
    pub fn encode<'a>(self, pattern: &[u32], buffer: &'a mut [u8]) -> Result<Burst<'a>> {
        let size = self.size(pattern)?;
        let image = buffer
            .get_mut(..size)
            .ok_or(Error::Invalid(Invalid::Buffer))?;
        image.fill(0);
        let wave = u64::from(self.period) * self.bit;
        let (mut at, mut rest) = (0, 0);
        for (i, time) in pattern.iter().enumerate() {
            let time = u64::from(*time) * GAIN;
            if i % 2 == 0 {
                for _ in 0..time / wave {
                    light(image, at, self.lit as usize);
                    at += self.period as usize;
                }
                rest += time % wave;
            } else {
                let time = time + rest;
                at += (time / self.bit) as usize;
                rest = time % self.bit;
            }
        }
        Ok(Burst(image))
    }
}

/// Set `count` bits from bit `at`, most significant bit first. Bits past
/// the end are dropped. linux: append_pulse.
pub(crate) fn light(image: &mut [u8], at: usize, count: usize) {
    let end = at + count;
    let mut at = at;
    while at < end {
        let skip = at % 8;
        let run = (8 - skip).min(end - at);
        let Some(byte) = image.get_mut(at / 8) else {
            return;
        };
        *byte |= (0xff_u8 << (8 - run)) >> skip;
        at += run;
    }
}
