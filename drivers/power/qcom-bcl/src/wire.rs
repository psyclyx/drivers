//! Battery conversions. linux: bcl_pmic5.c.
use crate::{Error, Invalid, Result};
/// Extended current range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Range {
    /// Normal.
    Nominal,
    /// Twice nominal range.
    Double,
    /// Two and a half times nominal range.
    Extended,
}

impl Range {
    /// Parse a one to four byte little-endian NVMEM cell.
    pub fn from_cell(cell: &[u8]) -> Result<Self> {
        let Some((&n, pad)) = cell.split_first() else {
            return Err(Error::Invalid(Invalid::Range));
        };
        if pad.len() > 3 || pad.iter().any(|&b| b != 0) {
            return Err(Error::Invalid(Invalid::Range));
        }
        match n {
            0 => Ok(Self::Nominal),
            1 => Ok(Self::Double),
            2 => Ok(Self::Extended),
            _ => Err(Error::Invalid(Invalid::Range)),
        }
    }
    const fn tenths(self) -> u32 {
        match self {
            Self::Nominal => 10,
            Self::Double => 20,
            Self::Extended => 25,
        }
    }
}
/// Per-instance calibration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scale {
    /// ADC range.
    pub range: Range,
    /// Use the QG 5 A ADC path.
    pub qg: bool,
    /// Comparator and sample use equal shifts.
    pub unshifted: bool,
    /// Current control mode with a separate severe comparator.
    pub ccm: bool,
}

/// Programmed voltage thresholds in millivolts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VoltageTrips {
    /// ADC-based trip.
    pub adc: u32,
    /// First comparator.
    pub low: u32,
    /// Second comparator.
    pub severe: u32,
}

/// Replace both current thresholds in mA, using None to return a firmware value.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// First comparator.
    pub high: Option<u32>,
    /// Severe comparator.
    pub severe: Option<u32>,
}

/// Current comparator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurrentTrip {
    /// High current.
    High,
    /// Very high current.
    Severe,
}

impl CurrentTrip {
    pub(crate) const fn index(self) -> usize {
        match self {
            Self::High => 0,
            Self::Severe => 1,
        }
    }
}
impl Scale {
    /// PMIC5 conventions without optional hardware modes.
    pub const PMIC5: Self = Self {
        range: Range::Nominal,
        qg: false,
        unshifted: false,
        ccm: false,
    };
    const fn factor(self) -> u32 {
        self.range.tenths() * if self.ccm { 15_625 } else { 78_127 }
    }
    /// linux: convert_adc_to_ibat_val, signed milliamperes.
    #[inline]
    pub const fn current(self, code: u8) -> i32 {
        code.cast_signed() as i32 * self.factor().cast_signed()
            / if self.qg { 2000 } else { 10_000 }
    }
    const fn divisor(self) -> u32 {
        if self.qg {
            4000
        } else if self.unshifted {
            10_000
        } else {
            20_000
        }
    }
    /// linux: convert_ibat_to_adc_val and convert_ibat_to_ccm_val.
    /// The CCM severe threshold saturates at its specified maximum.
    pub fn encode(self, which: CurrentTrip, ma: u32) -> Result<u8> {
        if self.ccm && which == CurrentTrip::Severe {
            let delta = ma
                .checked_sub(800)
                .ok_or(Error::Invalid(Invalid::Current(ma)))?;
            return Ok((delta / 100).min(14) as u8);
        }
        let code = u64::from(ma) * u64::from(self.divisor()) / u64::from(self.factor());
        u8::try_from(code).map_err(|_| Error::Invalid(Invalid::Current(ma)))
    }
    /// Effective comparator level after quantization.
    pub fn threshold(self, which: CurrentTrip, code: u8) -> u32 {
        if self.ccm && which == CurrentTrip::Severe {
            800 + 100 * u32::from(code.min(14))
        } else {
            u32::from(code) * self.factor() / self.divisor()
        }
    }
    /// Voltage comparator register triplet, starting at BCL_VBAT_ADC_LOW.
    pub fn voltage_trips(self, raw: [u8; 3]) -> VoltageTrips {
        let cmp = |v: u8| (2250 + u32::from(v) * 25).min(3600);
        VoltageTrips {
            adc: u32::from(raw[0]) * 49_827 / if self.unshifted { 1000 } else { 2000 },
            low: cmp(raw[1]),
            severe: cmp(raw[2]),
        }
    }
    /// Apply optional overrides without allowing comparator inversion.
    pub fn limits(self, original: [u8; 2], limits: Limits) -> Result<[u8; 2]> {
        let mut pair = original;
        if let Some(ma) = limits.high {
            pair[0] = self.encode(CurrentTrip::High, ma)?;
        }
        if let Some(ma) = limits.severe {
            pair[1] = self.encode(CurrentTrip::Severe, ma)?;
        }
        if limits.high.is_some() || limits.severe.is_some() {
            self.ordered(pair)?;
        }
        Ok(pair)
    }
    fn ordered(self, pair: [u8; 2]) -> Result<()> {
        if self.threshold(CurrentTrip::High, pair[0])
            >= self.threshold(CurrentTrip::Severe, pair[1])
        {
            return Err(Error::Invalid(Invalid::Order));
        }
        Ok(())
    }
    /// Change one comparator, preserving the peer's exact hardware code.
    /// None restores the firmware code for this comparator.
    pub fn replace(
        self,
        live: [u8; 2],
        firmware: [u8; 2],
        which: CurrentTrip,
        ma: Option<u32>,
    ) -> Result<[u8; 2]> {
        let i = which.index();
        let mut pair = live;
        pair[i] = if let Some(v) = ma {
            self.encode(which, v)?
        } else {
            firmware[i]
        };
        if ma.is_some() || pair != firmware {
            self.ordered(pair)?;
        }
        Ok(pair)
    }
}
/// linux: convert_adc_to_vbat_val, millivolts.
#[inline]
pub const fn voltage(code: u8) -> u32 {
    code as u32 * 49_827 / 1000
}
