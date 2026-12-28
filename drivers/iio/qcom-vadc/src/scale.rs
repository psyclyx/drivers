//! Calibrated ADC5 and ADC7 conversions. linux: qcom-vadc-common.c.
use crate::{Error, Invalid, Result};

/// Calibrated voltage reference, in microvolts.
pub const REFERENCE: u32 = 1_875_000;
/// Full-scale voltage code on both PMIC generations.
pub const FULL_SCALE: u16 = 0x70e4;
/// ADC7 ratiometric denominator, also that of ADC5 Gen3.
pub const RATIO: u16 = 0x4000;
/// ADC5 Gen4 ratiometric denominator.
pub const RATIO16: u16 = 0xffff;
pub use thermal::Curve;
/// Sensor prescale for voltage and current paths. The ADC sees the
/// input multiplied by numerator / denominator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Divider {
    numerator: u32,
    denominator: u32,
}
impl Divider {
    /// No divider.
    pub const UNITY: Self = Self {
        numerator: 1,
        denominator: 1,
    };
    /// Voltage, shunt or current path gain.
    pub const fn new(numerator: u32, denominator: u32) -> Option<Self> {
        if numerator == 0 || denominator == 0 {
            None
        } else {
            Some(Self {
                numerator,
                denominator,
            })
        }
    }
    fn expand(self, value: i64) -> Result<i32> {
        i32::try_from(value * i64::from(self.denominator) / i64::from(self.numerator))
            .map_err(|_| Error::Invalid(Invalid::Scale))
    }
    /// Input of the ADC in microvolts, zero for a negative code.
    pub(crate) fn pin_uv(code: u16) -> i64 {
        let raw = if code > 0x7fff { 0 } else { code };
        i64::from(raw) * i64::from(REFERENCE) / i64::from(FULL_SCALE)
    }
    /// Calibrated voltage in microvolts. Negative noise at ground
    /// saturates to zero as on the hardware-calibrated Linux path.
    pub fn voltage(self, code: u16) -> Result<i32> {
        self.expand(Self::pin_uv(code))
    }
    /// Invert a microvolt setpoint to a raw comparator code.
    pub fn code(self, uv: u32) -> Result<u16> {
        let pin = u64::from(uv) * u64::from(self.numerator) / u64::from(self.denominator);
        let raw = pin
            .checked_mul(u64::from(FULL_SCALE))
            .ok_or(Error::Invalid(Invalid::Scale))?
            / u64::from(REFERENCE);
        if raw > 0x7fff {
            return Err(Error::Invalid(Invalid::Scale));
        }
        Ok(raw as u16)
    }
    /// Signed current in microamps for three current-sense paths.
    pub fn current(self, code: u16, path: Current) -> Result<i32> {
        let raw = i64::from(code.cast_signed());
        self.expand(match path {
            Current::Battery => raw * 10_000_000 / 0x7fff,
            Current::Voltage => raw * i64::from(REFERENCE) / i64::from(FULL_SCALE),
            Current::Raw => raw,
        })
    }
}
/// Hardware current-measurement path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Current {
    /// ADC5 10 A full scale.
    Battery,
    /// ADC voltage and transfer ratio.
    Voltage,
    /// Signed raw code and transfer ratio.
    Raw,
}
/// Convert ADC7 ratio code to ohms.
pub fn resistance(code: u16, pullup: u32) -> Result<u32> {
    resistance_of(code, pullup, RATIO)
}
/// Convert a ratio code of the given full scale to ohms. Linux saturates
/// where the result leaves its range, this returns an error.
/// linux: adc_code_to_resistance.
pub fn resistance_of(code: u16, pullup: u32, full: u16) -> Result<u32> {
    if code >= full || pullup == 0 {
        return Err(Error::Invalid(Invalid::Scale));
    }
    u32::try_from(u64::from(code) * u64::from(pullup) / u64::from(full - code))
        .map_err(|_| Error::Invalid(Invalid::Scale))
}
/// Convert a resistor in ohms to a comparator code.
pub fn ratio_code(ohms: u32, pullup: u32) -> Result<u16> {
    ratio_code_of(ohms, pullup, RATIO)
}
/// Convert a resistor in ohms to a comparator code of a full scale.
/// linux: adc_tm_scale_therm_voltage_100k_gen3.
pub fn ratio_code_of(ohms: u32, pullup: u32, full: u16) -> Result<u16> {
    if pullup == 0 {
        return Err(Error::Invalid(Invalid::Scale));
    }
    Ok((u64::from(ohms) * u64::from(full) / (u64::from(ohms) + u64::from(pullup))) as u16)
}
/// Temperature transfer functions in millidegrees Celsius.
#[derive(Debug, Clone, Copy)]
pub enum Temperature<'a> {
    /// PMIC5 die.
    Die5,
    /// PMIC7 die.
    Die7,
    /// PMIC5 charger.
    Charger,
    /// PMIC5 SMB temperature.
    Smb,
    /// PMIC5 sensing an SMB1396/1398 TEMP or IIN feedback pin.
    Smb1398,
    /// PMIC7 SMB die temperature.
    Smb7,
    /// ADC5 battery thermistor, including IIO quantization.
    Battery(crate::ntc::Battery),
    /// NTC map indexed by millivolts.
    Thermistor(Curve<'a>),
    /// NTC map indexed by ohms, with pullup resistance in ohms.
    Ratio(Curve<'a>, u32),
    /// The same on ADC5 Gen4, whose ratios have 16 bits.
    Ratio16(Curve<'a>, u32),
    /// Die sensor by the voltage table of ADC5 Gen3 and later.
    Die,
    /// Die sensor of a lite temperature alarm.
    DieLite,
    /// PMIC7 charger, also on ADC5 Gen4.
    Charger7,
}
impl Temperature<'_> {
    /// Apply a calibrated conversion. The ratio path bypasses the divider.
    pub fn convert(self, code: u16, divider: Divider) -> Result<i32> {
        if let Self::Ratio(curve, pullup) = self {
            return Ok(curve.temperature(resistance(code, pullup)?));
        }
        if let Self::Ratio16(curve, pullup) = self {
            return Ok(curve.temperature(resistance_of(code, pullup, RATIO16)?));
        }
        if let Self::Smb1398 = self {
            return smb1398(Divider::pin_uv(code), divider);
        }
        let voltage = divider.voltage(code)?;
        Ok(match self {
            Self::Die5 => voltage / 2 - 273_150,
            Self::Die7 => die7(voltage),
            // linux: qcom_vadc_scale_hw_pm7_smb_temp.
            Self::Smb7 => i32::try_from(
                ((25_000 * i64::from(voltage) - 24_885_000_000) / 89_400 + 25_000).max(0),
            )
            .map_err(|_| Invalid::Scale)?,
            Self::Die => die(voltage),
            Self::DieLite => DIE_LITE.temperature(voltage.cast_unsigned()),
            // linux: qcom_vadc_scale_hw_pm7_chg_temp.
            Self::Charger7 => {
                i32::try_from(((30_303 * i64::from(voltage) - 27_712_000_000) / 100_000).max(0))
                    .map_err(|_| Invalid::Scale)?
            }
            Self::Charger => 377_500 - voltage / 4,
            Self::Smb => 419_400 - (i64::from(voltage) * 100 / 356) as i32,
            Self::Battery(battery) => battery.deci_celsius(voltage.cast_unsigned() / 1000) * 100,
            Self::Thermistor(curve) => curve.temperature(voltage.cast_unsigned() / 1000),
            Self::Ratio(..) | Self::Ratio16(..) | Self::Smb1398 => unreachable!(),
        })
    }
}
/// linux: qcom_vadc_scale_hw_smb1398_temp. Apply the prescale and
/// temperature slope in a single division.
pub(crate) fn smb1398(pin_uv: i64, divider: Divider) -> Result<i32> {
    let scaled =
        pin_uv * i64::from(divider.denominator) * 100 / (i64::from(divider.numerator) * 340);
    i32::try_from(scaled - 268_235).map_err(|_| Invalid::Scale.into())
}
/// linux: qcom-vadc-common.c adcmap_gen3_die_temp_lite.
const DIE_LITE: Curve<'static> = match Curve::new(&[
    (833_200, -60_000),
    (798_300, -40_000),
    (762_900, -20_000),
    (727_100, 0),
    (690_900, 20_000),
    (654_400, 40_000),
    (617_500, 60_000),
    (580_400, 80_000),
    (543_000, 100_000),
    (505_400, 120_000),
    (467_600, 140_000),
    (429_600, 160_000),
]) {
    Ok(c) => c,
    Err(_) => panic!("die sensor table"),
};
/// Interpolate the die sensor voltage between points 20 °C apart, from
/// the hotter one. linux: qcom_vadc7_scale_hw_calib_die_temp with
/// adcmap7_die_temp. Older kernels use the slopes of [`die7`].
#[must_use]
pub fn die(uv: i32) -> i32 {
    const POINTS: [i32; 12] = [
        433_700, 473_100, 512_400, 551_500, 590_500, 629_300, 667_900, 706_400, 744_600, 782_500,
        820_100, 857_300,
    ];
    let i = POINTS.partition_point(|&p| p < uv);
    if i == 0 {
        return -60_000;
    }
    if i == POINTS.len() {
        return 160_000;
    }
    let hot = -60_000 + 20_000 * i32::from(i as u8);
    hot - (POINTS[i] - uv) * 20_000 / (POINTS[i] - POINTS[i - 1])
}
/// PMIC7 piecewise sensor characteristics. Each slope covers 20 °C.
pub fn die7(uv: i32) -> i32 {
    const POINTS: [(i32, i32); 12] = [
        (433_700, 1967),
        (473_100, 1964),
        (512_400, 1957),
        (551_500, 1949),
        (590_500, 1940),
        (629_300, 1930),
        (667_900, 1921),
        (706_400, 1910),
        (744_600, 1896),
        (782_500, 1878),
        (820_100, 1859),
        (857_300, 0),
    ];
    let i = POINTS.partition_point(|p| p.0 <= uv);
    if i == 0 {
        return -60_000;
    }
    if i == POINTS.len() {
        return 160_000;
    }
    let (min, slope) = POINTS[i - 1];
    -60_000 + 20_000 * i32::from((i - 1) as u8) + (uv - min) * 1000 / slope
}

/// Ordered resistor-ladder bands in millivolts. Linux
/// drivers/soc/oplus/device_info/device_info.c compares processed ADC
/// readings to pairs of inclusive endpoints. The platform defines the
/// ranges and the meaning of each index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ladder<'a>(&'a [(u32, u32)]);
impl<'a> Ladder<'a> {
    /// Bands may meet at a shared endpoint, but cannot cross or descend.
    pub fn new(bands: &'a [(u32, u32)]) -> Result<Self> {
        if bands.is_empty() {
            return Err(Invalid::Window.into());
        }
        let mut previous = 0;
        for &(low, high) in bands {
            if low < previous || low > high {
                return Err(Invalid::Window.into());
            }
            previous = high;
        }
        Ok(Self(bands))
    }
    /// Select the first matching band after truncating to millivolts.
    /// Report an open gap or out-of-range reading as no match.
    #[inline]
    #[must_use]
    pub fn select(self, microvolts: u32) -> Option<usize> {
        let mv = microvolts / 1000;
        let index = self.0.partition_point(|&(_, upper)| upper < mv);
        let &(low, _) = self.0.get(index)?;
        (low <= mv).then_some(index)
    }
    /// Classify a raw hardware-calibrated ADC5 or ADC7 code.
    #[inline]
    pub fn decode(self, code: u16, prescale: Divider) -> Result<Option<usize>> {
        let uv = prescale.voltage(code)?;
        Ok(self.select(uv.cast_unsigned()))
    }
}
