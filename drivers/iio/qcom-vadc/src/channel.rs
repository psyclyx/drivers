//! Calibrated voltage and temperature for consumers sharing the SPMI bus.
//! linux: adc5_do_conversion, adc7_do_conversion and qcom_vadc_scale_hw_calib.
use crate::{
    Calibration, Channel, Controller, Invalid, Result,
    scale::{Divider, Temperature},
};
use hw::{Diag, Sleep};
use spmi::Spmi;
/// A hardware-calibrated ADC input and its gain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Voltage {
    /// Acquisition with absolute calibration.
    pub channel: Channel,
    /// The converter sees the input multiplied by this ratio.
    pub divider: Divider,
}
impl Voltage {
    pub(crate) fn check(self) -> Result<()> {
        if self.channel.calibration != Calibration::Absolute {
            return Err(Invalid::Scale.into());
        }
        Ok(())
    }
    /// Scale an absolute raw result into nonnegative microvolts.
    /// Preserve the hardware reset sentinel and saturate ground noise.
    pub fn scale(self, raw: u16) -> Result<u32> {
        self.check()?;
        if raw == 0x8000 {
            return Err(crate::Fault::Data.into());
        }
        u32::try_from(self.divider.voltage(raw)?).map_err(|_| Invalid::Scale.into())
    }
}
impl<B: Spmi + ?Sized> adc::Voltage<B> for Controller {
    type Channel = Voltage;
    type Error = crate::Error;
    async fn microvolts<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        channel: Voltage,
    ) -> Result<u32> {
        channel.check()?;
        channel.scale(self.read(b, h, channel.channel).await?)
    }
}

/// ADC5 pin voltage relative to the 1.875 V excitation rail. For
/// unscaled ratiometric inputs such as BAT_ID. ADC7 ratio codes have
/// different units and are rejected before bus access.
pub struct Bias<'a>(pub &'a mut Controller);
impl<B: Spmi + ?Sized> adc::Voltage<B> for Bias<'_> {
    type Channel = Channel;
    type Error = crate::Error;
    async fn microvolts<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        channel: Channel,
    ) -> Result<u32> {
        if channel.calibration != Calibration::Ratiometric
            || self.0.generation() != crate::Generation::Adc5
        {
            return Err(Invalid::Scale.into());
        }
        let code = self.0.read(b, h, channel).await?;
        Ok(Divider::UNITY.voltage(code)?.cast_unsigned())
    }
}

/// A calibrated input on a borrowed ADC. The client supplies its
/// channel wiring and shares the bus with the acquisition engine.
pub struct Thermometer<'a> {
    /// Conversion engine after start.
    pub adc: &'a mut Controller,
    /// Digital settings for this input.
    pub channel: Channel,
    /// Analog prescaler for voltage-based conversions.
    pub divider: Divider,
    /// Die calibration or external thermal transfer function.
    pub scale: Temperature<'a>,
}
impl<B: Spmi + ?Sized> thermal::Sensor<B> for Thermometer<'_> {
    type Error = crate::Error;
    async fn temperature<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<i32> {
        let calibration = match self.scale {
            Temperature::Ratio(_, 0) => return Err(Invalid::Scale.into()),
            Temperature::Ratio(..) | Temperature::Battery(_) => Calibration::Ratiometric,
            Temperature::Thermistor(_) => self.channel.calibration,
            _ => Calibration::Absolute,
        };
        if self.channel.calibration == Calibration::None || self.channel.calibration != calibration
        {
            return Err(Invalid::Scale.into());
        }
        let code = self.adc.read(b, h, self.channel).await?;
        self.scale.convert(code, self.divider)
    }
}
