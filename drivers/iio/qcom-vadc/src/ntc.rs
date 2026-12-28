//! NTC transfers for ADC5/ADC7 requests and TM5/TM7 comparators.
//! linux: qcom-vadc-common.c qcom_vadc_scale_hw_calib_batt_therm_*,
//! qcom_vadc7_scale_hw_calib_therm and adc-tm-common.c
//! adc_tm_scale_therm_voltage_100k{,_adc7}, therm_fwd_scale{,_adc7}.
use crate::{
    Calibration, Channel, Fault, Generation, Invalid, Irq, Monitor, Result, Window,
    scale::{Curve, Divider, RATIO, RATIO16, Temperature, ratio_code_of, resistance_of},
};
use hw::{Diag, Sleep};
use spmi::Spmi;
mod points;

const PULLUP: u32 = 100_000;

/// One-degree NTCG104EF104 voltage table for ADC5 conversions. TM5
/// comparators always use the five-degree table, even on this input.
pub const FINE: Temperature<'static> = Temperature::Thermistor(points::FINE);

/// ADC5 battery input. The pull-up is selected by the analog mux.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Battery {
    /// Alium, 30 kΩ.
    K30,
    /// Alternate 30 kΩ transfer from OPLUS_FEATURE_CHG_BASIC.
    K30Oplus,
    /// Alium, 100 kΩ.
    K100,
    /// Alium, 400 kΩ.
    K400,
}
impl Battery {
    /// IIO reports tenths of a degree. The interpolation moves toward
    /// the colder knot even for temperatures below zero.
    pub fn deci_celsius(self, millivolts: u32) -> i32 {
        let curve = match self {
            Self::K30 => points::BAT30,
            Self::K30Oplus => points::LOW30,
            Self::K100 => points::BAT100,
            Self::K400 => points::BAT400,
        };
        curve.temperature(millivolts).div_euclid(100)
    }
}

/// NTCG104EF104 with 100 kΩ pull-up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scale {
    /// Five-degree table. ADC5 reads millivolts and TM5 reads microvolts.
    Tm5,
    /// ADC7 resistance with physical millidegrees Celsius.
    Tm7,
    /// Downstream ADC7 IIO and TM7 thermal ABI, 1024 units per degree.
    /// Use this for thresholds and readings expressed on that scale.
    Tm7Linux,
    /// ADC5 Gen4 resistance with physical millidegrees Celsius.
    Gen4,
    /// The same on the downstream scale of [`Scale::Tm7Linux`].
    Gen4Linux,
}
impl Scale {
    /// Transfer for a single conversion on the corresponding ADC.
    pub const fn input(self) -> Temperature<'static> {
        match self {
            Self::Tm5 => Temperature::Thermistor(points::ADC5),
            Self::Tm7 => Temperature::Ratio(points::ADC7, PULLUP),
            Self::Tm7Linux => Temperature::Ratio(points::ADC7_LINUX, PULLUP),
            Self::Gen4 => Temperature::Ratio16(points::ADC7, PULLUP),
            Self::Gen4Linux => Temperature::Ratio16(points::ADC7_LINUX, PULLUP),
        }
    }
    fn curve(self) -> Curve<'static> {
        match self {
            Self::Tm5 => points::TM5,
            Self::Tm7 | Self::Gen4 => points::ADC7,
            Self::Tm7Linux | Self::Gen4Linux => points::ADC7_LINUX,
        }
    }
    const fn full(self) -> u16 {
        match self {
            Self::Gen4 | Self::Gen4Linux => RATIO16,
            _ => RATIO,
        }
    }
    /// Convert a latched comparator sample, retaining TM5 precision.
    pub fn temperature(self, code: u16) -> Result<i32> {
        if code > 0x7fff && self.full() == RATIO {
            return Err(Fault::Data.into());
        }
        let value = match self {
            Self::Tm5 => Divider::UNITY.voltage(code)?.cast_unsigned(),
            _ => resistance_of(code, PULLUP, self.full())?,
        };
        Ok(self.curve().temperature(value))
    }
    fn threshold(self, temp: i32, hot: bool) -> Result<u16> {
        let value = self.curve().threshold(temp).map_err(|_| Invalid::Window)?;
        let code = match self {
            Self::Tm5 => Divider::UNITY.code(value)?,
            _ => ratio_code_of(value, PULLUP, self.full())?,
        };
        // The inverse rounds toward the cold knot, then the ADC floors
        // the code. Check the quantized sample in the requested direction.
        let sample = self.temperature(code)?;
        if hot && sample < temp {
            code.checked_sub(1).ok_or(Invalid::Window.into())
        } else if !hot && sample > temp {
            code.checked_add(1).ok_or(Invalid::Window.into())
        } else {
            Ok(code)
        }
    }
    /// Resolve the latched flags and sample together. Both thresholds
    /// can have fired before a single IRQ was serviced.
    pub fn event(self, irq: &Irq, slot: u8) -> Result<Option<Event>> {
        let bit = 1u8.checked_shl(u32::from(slot)).ok_or(Invalid::Window)?;
        if (irq.high | irq.low) & bit == 0 {
            return Ok(None);
        }
        let code = irq.codes[usize::from(slot)].ok_or(Fault::Data)?;
        Ok(Some(Event {
            cold: irq.high & bit != 0,
            hot: irq.low & bit != 0,
            temperature: self.temperature(code)?,
        }))
    }
}

/// A serviced thermal comparator slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// High ADC code threshold crossed.
    pub cold: bool,
    /// Low ADC code threshold crossed.
    pub hot: bool,
    /// Captured reading in the units of the selected scale.
    pub temperature: i32,
}

/// One or both bounds in the units of the selected scale.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trips {
    /// Analog transfer.
    pub scale: Scale,
    /// Falling temperature.
    pub cold: Option<i32>,
    /// Rising temperature.
    pub hot: Option<i32>,
    /// Hardware timer selector.
    pub interval: u8,
}
impl Trips {
    /// Map the bounds to the opposite voltage comparators. Reject trips
    /// beyond the table or a window which collapses after quantization.
    pub fn window(self) -> Result<Window> {
        let window = self.resolve()?;
        window.encode()?;
        Ok(window)
    }
    /// The same without the limits of the TM5 and TM7 registers.
    pub(crate) fn resolve(self) -> Result<Window> {
        if matches!((self.cold,self.hot),(Some(cold),Some(hot)) if cold>=hot) {
            return Err(Invalid::Window.into());
        }
        Ok(Window {
            low: self
                .hot
                .map(|t| self.scale.threshold(t, true))
                .transpose()?,
            high: self
                .cold
                .map(|t| self.scale.threshold(t, false))
                .transpose()?,
            interval: self.interval,
        })
    }
}
impl Monitor {
    /// Program the NTC comparator on a matching ratiometric channel.
    pub async fn arm_thermal<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slot: u8,
        channel: Channel,
        trips: Trips,
    ) -> Result<()> {
        let adc5 = trips.scale == Scale::Tm5;
        if channel.calibration != Calibration::Ratiometric
            || adc5 != (self.generation() == Generation::Adc5)
        {
            return Err(Invalid::Scale.into());
        }
        self.arm(b, h, slot, channel, trips.window()?).await
    }
}
