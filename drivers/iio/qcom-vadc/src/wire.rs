//! Register fields from qcom-spmi-adc5.c, adc-tm5.c and adc-tm7.c.
use crate::{Error, Invalid, Result};
/// Hardware family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Generation {
    /// PMIC5 local channels including charger inputs.
    Adc5,
    /// PMIC7 with remote slave selection.
    Adc7,
}
/// Digital controller version.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Revision {
    /// REVISION2.
    pub major: u8,
    /// REVISION1.
    pub minor: u8,
}
/// Calibration method in DIG_PARAM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Calibration {
    /// Raw input.
    None,
    /// Reference to ADC supply.
    Ratiometric,
    /// Absolute voltage.
    Absolute,
}
/// Sampling and digital filtering parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sampling {
    /// Decimation ratio in samples.
    pub decimation: u16,
    /// Number of hardware averages. Power of two up to sixteen.
    pub average: u8,
}
impl Sampling {
    /// DEC_RATIO_SEL and FAST_AVG_CTL fields.
    pub fn fields(self, generation: Generation) -> Result<(u8, u8)> {
        let decimation = match (generation, self.decimation) {
            (Generation::Adc5, 250) | (Generation::Adc7, 85) => 0,
            (Generation::Adc5, 420) | (Generation::Adc7, 340) => 1,
            (Generation::Adc5, 840) | (Generation::Adc7, 1360) => 2,
            _ => return Err(Error::Invalid(Invalid::Rate)),
        };
        if !self.average.is_power_of_two() || self.average > 16 {
            return Err(Error::Invalid(Invalid::Rate));
        }
        Ok((decimation, self.average.trailing_zeros() as u8))
    }
}
/// ADC channel and hardware setup.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel {
    /// Local channel for ADC5. ADC7 places the source SID in bits 11:8.
    pub id: u16,
    /// Calibration selection.
    pub calibration: Calibration,
    /// Request a fresh calibration for this conversion.
    pub fresh: bool,
    /// Acquisition time in microseconds.
    pub settle_us: u32,
    /// Digital sampling.
    pub sampling: Sampling,
}
/// Validated single conversion fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fields {
    /// ADC7 source slave.
    pub sid: u8,
    /// Channel byte.
    pub mux: u8,
    /// DIG_PARAM bits 6:2.
    pub digital: u8,
    /// FAST_AVG_CTL sample exponent.
    pub average: u8,
    /// Hardware delay code.
    pub delay: u8,
}
impl Channel {
    /// Validate the entire request before writes to the target.
    pub fn fields(self, generation: Generation, revision: Revision) -> Result<Fields> {
        if self.id >= 4096 || generation == Generation::Adc5 && self.id > 255 {
            return Err(Error::Invalid(Invalid::Channel));
        }
        let (decimation, average) = self.sampling.fields(generation)?;
        let delay =
            settle(self.settle_us, generation, revision).ok_or(Error::Invalid(Invalid::Delay))?;
        Ok(Fields {
            sid: (self.id >> 8) as u8,
            mux: self.id as u8,
            digital: (u8::from(self.fresh) << 6)
                | ((self.calibration as u8) << 4)
                | (decimation << 2),
            average,
            delay,
        })
    }
}
/// The legacy ADC5 table has two additional sub-millisecond steps.
pub fn settle(us: u32, generation: Generation, revision: Revision) -> Option<u8> {
    const EARLY: [u32; 16] = [
        15, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 2000, 4000, 6000, 8000, 10000,
    ];
    const LATE: [u32; 16] = [
        15, 100, 200, 300, 400, 500, 600, 700, 1000, 2000, 4000, 8000, 16000, 32000, 64000, 128_000,
    ];
    let times = if generation == Generation::Adc7 || (revision.major, revision.minor) >= (5, 3) {
        LATE
    } else {
        EARLY
    };
    times.iter().position(|&t| t == us).map(|i| i as u8)
}
impl Fields {
    /// Preserve the reserved bits in a conversion request.
    pub fn apply(self, data: &mut [u8; 6], generation: Generation) {
        data[0] = (data[0] & 0x83) | self.digital;
        data[1] = (data[1] & 0x78) | self.average | if self.average > 0 { 128 } else { 0 };
        data[2] = self.mux;
        data[3] = (data[3] & 0xf0) | self.delay;
        if generation == Generation::Adc5 {
            data[4] |= 128;
            data[5] |= 128;
        }
    }
}
