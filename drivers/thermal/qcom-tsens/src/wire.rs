//! Signed deci-degree fields, redundant samples and thresholds.
use crate::{
    Error, Invalid, Result,
    regs::{
        TSENS_TM_LOWER_THRESHOLD_MASK, TSENS_TM_SN_LAST_TEMP_MASK, TSENS_TM_SN_STATUS_VALID_BIT,
        TSENS_TM_UPPER_THRESHOLD_MASK,
    },
};
/// Sign-extend the low twelve bits. linux: msm_tsens_convert_temp.
#[inline]
pub const fn decode(value: u32) -> i32 {
    ((value << 20).cast_signed() >> 20) * 100
}
/// Quantize toward zero in units of 100 millidegrees.
#[inline]
pub const fn encode(milli: i32) -> Result<u32> {
    if milli < -204_800 || milli > 204_700 {
        return Err(Error::Invalid(Invalid::Temperature(milli)));
    }
    Ok((milli / 100).cast_unsigned() & TSENS_TM_SN_LAST_TEMP_MASK)
}
/// Reliability of the reported code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quality {
    /// Hardware marked this reading valid.
    Valid,
    /// Two consecutive conversions agreed.
    Repeated,
    /// No validity bit or matching adjacent pair, first reading retained.
    Unstable,
}

/// One temperature measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Millidegrees Celsius.
    pub milli: i32,
    /// Validity or redundancy check.
    pub quality: Quality,
}

impl Sample {
    /// linux: tsens2xxx_get_temp. Read at most three times.
    #[inline]
    pub fn read(mut read: impl FnMut() -> Result<u32>) -> Result<Self> {
        let mut codes = [0; 3];
        for v in &mut codes {
            let r = read()?;
            *v = decode(r);
            if r & TSENS_TM_SN_STATUS_VALID_BIT != 0 {
                return Ok(Self {
                    milli: *v,
                    quality: Quality::Valid,
                });
            }
        }
        let [x, y, z] = codes;
        if x == y || y == z {
            Ok(Self {
                milli: y,
                quality: Quality::Repeated,
            })
        } else {
            Ok(Self {
                milli: x,
                quality: Quality::Unstable,
            })
        }
    }
}
/// Version of the block. linux: `VER_MAJOR`, `VER_MINOR` in tsens-v2.c.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Version {
    /// Major version.
    pub major: u8,
    /// Minor version.
    pub minor: u16,
}
impl Version {
    /// From `TSENS_HW_VER`.
    pub const fn from_bits(v: u32) -> Self {
        Self {
            major: (v >> 28) as u8,
            minor: (v >> 16) as u16 & 0xfff,
        }
    }
    /// If the block keeps the highest and the lowest temperature.
    /// linux: vendor `tsens_check_persist_data_feature()`.
    pub const fn has_peaks(self) -> bool {
        self.major > 2 && self.minor > 0
    }
}
/// A temperature that the block kept, and the sensor that measured it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Peak {
    /// Millidegrees Celsius.
    pub milli: i32,
    /// Hardware sensor.
    pub sensor: u8,
}
impl Peak {
    /// `None` before the first measurement.
    /// linux: vendor `tsens_dump_persist_data()`.
    pub const fn from_bits(v: u32) -> Option<Self> {
        if v & 1 << 20 == 0 {
            return None;
        }
        Some(Self {
            milli: (v as u16).cast_signed() as i32 * 100,
            sensor: (v >> 16) as u8 & 0xf,
        })
    }
}
/// Freezing comparator.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Zero {
    /// Raw comparator status.
    pub status: u32,
    /// Set threshold.
    pub set: i32,
    /// Reset threshold.
    pub reset: i32,
}

/// AP-owned one-shot thresholds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Trips {
    /// Falling trip or masked.
    pub low: Option<i32>,
    /// Rising trip or masked.
    pub high: Option<i32>,
}

impl From<thermal::Window> for Trips {
    /// Mask the corresponding TSENS interrupt for each absent edge.
    fn from(window: thermal::Window) -> Self {
        Self {
            low: window.low,
            high: window.high,
        }
    }
}

impl Trips {
    /// Replace only enabled fields and preserve the remaining bits.
    pub fn pack(self, old: u32) -> Result<u32> {
        let mut v = old;
        if let Some(t) = self.low {
            v = (v & !TSENS_TM_LOWER_THRESHOLD_MASK) | encode(t)?;
        }
        if let Some(t) = self.high {
            v = (v & !TSENS_TM_UPPER_THRESHOLD_MASK) | (encode(t)? << 12);
        }
        if self.low.is_some() && self.high.is_some() && decode(v) >= decode(v >> 12) {
            return Err(Error::Invalid(Invalid::Window));
        }
        Ok(v)
    }
    /// Current armed thresholds from a threshold register and mask.
    pub fn unpack(value: u32, mask: u32, id: u8) -> Self {
        let bit = 1u32.checked_shl(u32::from(id)).unwrap_or(0);
        if id >= 16 {
            return Self::default();
        }
        Self {
            low: (mask & bit == 0).then(|| decode(value)),
            high: (mask & (bit << 16) == 0).then(|| decode(value >> 12)),
        }
    }
}
/// Per-sensor bit pair in the upper/lower mask.
pub const fn pair(sensors: u16) -> u32 {
    sensors as u32 | ((sensors as u32) << 16)
}
