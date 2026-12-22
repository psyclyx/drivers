//! PMIC5 QG measurements, FIFO and configuration fields.
use crate::{Error, Fault, Invalid, Result, Unsupported};
/// ADC current range determined at probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Range {
    /// QG_ADC_IBAT_5A.
    A5,
    /// QG_ADC_IBAT_10A.
    A10,
}
impl Range {
    /// Peripheral type and subtype.
    pub fn detect([kind, sub]: [u8; 2]) -> Result<Self> {
        if kind != 0x0d {
            return Err(Error::Unsupported(Unsupported::Type(kind)));
        }
        match sub {
            3 => Ok(Self::A5),
            4 => Ok(Self::A10),
            v => Err(Error::Unsupported(Unsupported::Range(v))),
        }
    }
    /// Upper charge current used by qg_hw_init for this ADC path.
    pub const fn charge_limit_ua(self) -> u32 {
        match self {
            Self::A5 => 4_800_000,
            Self::A10 => 9_600_000,
        }
    }
    /// Signed microamps, positive for discharge. Applies to averaged
    /// 16-bit ADC codes and the sign-extended 24-bit accumulator.
    pub const fn current(self, raw: i32) -> i64 {
        let step = match self {
            Self::A5 => 152_588,
            Self::A10 => 305_176,
        };
        raw as i64 * step / 1000
    }
    /// Decode a normal sample, rejecting reset sentinels.
    pub fn sample(self, v: u16, i: u16) -> Result<Sample> {
        if v == 0x8000 || i == 0x8000 {
            return Err(Error::Device(Fault::Sample));
        }
        Ok(Sample {
            voltage_uv: voltage(v),
            current_ua: self.current(i.cast_signed().into()) as i32,
        })
    }
    /// Account for the partial accumulator when at least ten samples
    /// have been collected. Reject inconsistent counts and sums.
    pub fn partial(self, data: [u8; 7]) -> Result<Option<(Sample, u8)>> {
        let [v0, v1, v2, i0, i1, i2, count] = data;
        if count < 10 {
            return Ok(None);
        }
        let v = u32::from_le_bytes([v0, v1, v2, 0]) / u32::from(count);
        let i = (i32::from_le_bytes([0, i0, i1, i2]) >> 8) / i32::from(count);
        let raw_v = u16::try_from(v).map_err(|_| Error::Device(Fault::Sample))?;
        let raw_i = i16::try_from(i).map_err(|_| Error::Device(Fault::Sample))?;
        Ok(Some((self.sample(raw_v, raw_i.cast_unsigned())?, count)))
    }
}
/// Convert a voltage code to microvolts.
pub const fn voltage(raw: u16) -> u32 {
    (raw as u64 * 194_637 / 1000) as u32
}
/// Raw acquisition parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sampling {
    /// One to eight complete entries per interrupt.
    pub length: u8,
    /// Two to 256 raw samples, a power of two.
    pub samples: u16,
    /// Nominal 10 ms steps before any PMIC clock correction.
    pub interval_ms: u16,
}
impl Sampling {
    /// S2 normal measurement fields.
    pub fn encode(self) -> Result<[u8; 2]> {
        if !(1..=8).contains(&self.length)
            || !self.samples.is_power_of_two()
            || !(2..=256).contains(&self.samples)
            || !(10..=2550).contains(&self.interval_ms)
            || !self.interval_ms.is_multiple_of(10)
        {
            return Err(Error::Invalid(Invalid::Sampling));
        }
        Ok([
            ((self.length - 1) << 3) | (self.samples.trailing_zeros() as u8 - 1),
            (self.interval_ms / 10) as u8,
        ])
    }
    /// Current hardware cadence.
    pub fn decode([ctl, interval]: [u8; 2]) -> Result<Self> {
        if interval == 0 {
            return Err(Error::Device(Fault::Sample));
        }
        Ok(Self {
            length: ((ctl >> 3) & 7) + 1,
            samples: 2 << (ctl & 7),
            interval_ms: u16::from(interval) * 10,
        })
    }
    /// Actual sample period in milliseconds for a selected clock.
    pub const fn period(self, adjust: bool) -> u32 {
        let ms = self.interval_ms as u32;
        if adjust {
            (ms * 32_000 + 16_382) / 32_764
        } else {
            ms
        }
    }
}
/// Sleep qualification and open-circuit measurement parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SleepConfig {
    /// OCV timer, two to thirty minutes in four-minute steps.
    pub minutes: u8,
    /// OCV trend tolerance in microvolts.
    pub tolerance_uv: u16,
    /// Consecutive qualifying FIFO entries.
    pub length: u8,
    /// Sleep entry current in microamps.
    pub enter_ua: u32,
    /// Sleep exit current in microamps.
    pub exit_ua: u32,
}
impl SleepConfig {
    /// S3 timer, trend, length and two current fields. Short S2 FIFOs
    /// require one entry for sleep qualification.
    pub fn encode(self, sampling: Sampling) -> Result<[u8; 5]> {
        if !(2..=30).contains(&self.minutes)
            || !(self.minutes - 2).is_multiple_of(4)
            || self.tolerance_uv > 63 * 195
            || !(1..=8).contains(&self.length)
            || self.enter_ua >= self.exit_ua
            || self.exit_ua > 255 * 610
            || self.enter_ua / 610 == self.exit_ua / 610
        {
            return Err(Error::Invalid(Invalid::Sampling));
        }
        Ok([
            (self.minutes - 2) / 4,
            (self.tolerance_uv / 195) as u8,
            if sampling.length > 3 {
                self.length - 1
            } else {
                0
            },
            (self.enter_ua / 610) as u8,
            // linux: qg_hw_init. EXIT stores the delta from the quantized
            // ENTRY register, with both steps in 610 µA.
            (self.exit_ua / 610 - self.enter_ua / 610) as u8,
        ])
    }
}
/// One averaged voltage/current pair.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Sample {
    /// Battery voltage in microvolts.
    pub voltage_uv: u32,
    /// Positive discharge current in microamps.
    pub current_ua: i32,
}
/// A complete FIFO with an optional partial tail.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Batch {
    /// Original measurement cadence.
    pub(crate) sampling: Sampling,
    /// Effective interval in ms, including clock adjustment.
    pub(crate) interval_ms: u32,
    pub(crate) samples: [Sample; 8],
    pub(crate) len: u8,
    /// Accumulator mean and number of contributing readings.
    pub(crate) tail: Option<(Sample, u8)>,
}
impl Batch {
    /// Acquisition parameters.
    pub const fn sampling(&self) -> Sampling {
        self.sampling
    }
    /// Effective period of one sample, in ms.
    pub const fn interval_ms(&self) -> u32 {
        self.interval_ms
    }
    /// Accumulator mean and number of readings.
    pub const fn tail(&self) -> Option<(Sample, u8)> {
        self.tail
    }
    /// In FIFO order, excluding the partial tail.
    pub fn entries(&self) -> &[Sample] {
        &self.samples[..usize::from(self.len)]
    }
    /// Charge removed in microamp milliseconds across all readings.
    pub fn discharge(&self) -> i64 {
        let sum: i64 = self.entries().iter().map(|s| i64::from(s.current_ua)).sum();
        let tail = self
            .tail
            .map_or(0, |(s, n)| i64::from(s.current_ua) * i64::from(n));
        (sum * i64::from(self.sampling.samples) + tail) * i64::from(self.interval_ms)
    }
}
/// An ESR pulse with measured pre/post conditions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Esr {
    /// Before the pulse.
    pub before: Sample,
    /// After the pulse.
    pub after: Sample,
}
impl Esr {
    /// Qualify by the required voltage and current steps and return the
    /// rounded resistance in milliohms.
    pub fn milliohms(self, min_uv: u32, min_ua: u32) -> Option<u32> {
        let dv = self.after.voltage_uv.abs_diff(self.before.voltage_uv);
        let di = self.after.current_ua.abs_diff(self.before.current_ua);
        if di == 0 || di < min_ua || dv < min_uv {
            return None;
        }
        u32::try_from((u64::from(dv) * 1000 + u64::from(di / 2)) / u64::from(di)).ok()
    }
}
/// Monotonic SOC register representation, units of 1/255 full.
pub const fn monotonic(percent: u8) -> Option<u8> {
    if percent > 100 {
        None
    } else {
        Some((percent as u16 * 255 / 100) as u8)
    }
}
/// Percentage for a monotonic SOC register value, the inverse of
/// [`monotonic`].
pub const fn percent(raw: u8) -> u8 {
    ((raw as u16 * 100 + 127) / 255) as u8
}
