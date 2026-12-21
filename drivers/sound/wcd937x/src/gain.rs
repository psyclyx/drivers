//! Active analog gain and ADC power controls.
//! linux: wcd937x_snd_controls, wcd937x_ear_pa_gain_put,
//! wcd937x_tx_ch_pwr_level_put.
use crate::{
    Controller, Error, Invalid, Power, Result,
    error::{BUSY, STATE},
    io::{Byte, Io},
    regs::{ANA_EAR_COMPANDER_CTL, ANA_TX_CH1, ANA_TX_CH2, ANA_TX_CH3, HPH_L_EN, HPH_R_EN},
};
use hw::{Diag, Sleep};
use soundwire::Bus;

/// Playback channels with a codec gain register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Output {
    /// Left headphone channel.
    Left,
    /// Right headphone channel.
    Right,
    /// Earpiece without companding.
    Ear,
}
type Field = (Byte, u8, u8);
const GAIN: Error = Error::Invalid(Invalid::Gain);
const INPUT: Error = Error::Invalid(Invalid::Inputs);

impl Output {
    pub(crate) fn field(self, value: u8) -> Result<Field> {
        match self {
            Self::Ear if value <= 16 => Ok((ANA_EAR_COMPANDER_CTL, 0x7c, value << 2)),
            Self::Left | Self::Right if value <= 20 => Ok((
                if self == Self::Left {
                    HPH_L_EN
                } else {
                    HPH_R_EN
                },
                0x1f,
                20 - value,
            )),
            _ => Err(GAIN),
        }
    }
}
#[derive(Clone, Copy)]
pub(crate) enum Control {
    Gain(u8),
    Power(Power),
}
impl Control {
    pub(crate) fn field(self, adc: u8) -> Result<Field> {
        let reg = match adc {
            1 => ANA_TX_CH1,
            2 => ANA_TX_CH2,
            3 => ANA_TX_CH3,
            _ => return Err(INPUT),
        };
        match self {
            Self::Gain(n) if n <= 20 => Ok((reg, 0x1f, n)),
            Self::Gain(_) => Err(GAIN),
            Self::Power(p) if adc != 2 => Ok((reg, 0x60, (p as u8) << 5)),
            Self::Power(_) => Err(INPUT),
        }
    }
}
impl Controller {
    /// Change an active analog output gain. Keep the digital source
    /// muted across the transition. Headphones take 0 (quietest) through
    /// 20. The earpiece takes 0 (+6 dB) through 16 (−18 dB). A companded
    /// earpiece has no independently adjustable gain.
    pub async fn output_gain<T: Bus + ?Sized, R: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut T,
        rx: &R,
        h: &H,
        channel: Output,
        value: u8,
    ) -> Result<()> {
        let mut path = self.playing.ok_or(STATE)?;
        let (reg, mask, bits) = channel.field(value)?;
        match channel {
            Output::Left => path.left.as_mut().ok_or(STATE)?.gain = value,
            Output::Right => path.right.as_mut().ok_or(STATE)?.gain = value,
            Output::Ear => {
                let ear = path.ear.as_mut().ok_or(STATE)?;
                if ear.compander {
                    return Err(BUSY);
                }
                ear.gain = value;
            }
        }
        self.bind_links(tx, rx, h)?;
        let links = self.begin(tx, h)?;
        let result = Io::new(tx, h, links.tx).latch(reg, mask, bits).await;
        self.finish_output(tx, h, result).await?;
        self.playing = Some(path);
        Ok(())
    }
    /// Set the analog gain (0 to 20) of an active ADC, numbered 1 to 3.
    /// This preserves the current power and microphone hold bits.
    pub async fn adc_gain<T: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut T,
        h: &H,
        adc: u8,
        value: u8,
    ) -> Result<()> {
        self.adc_control(tx, h, adc, Control::Gain(value)).await
    }
    /// Set the active ADC1 or ADC3 analog power level. ADC2 shares
    /// these bit positions with the microphone hold controls.
    pub async fn adc_power<T: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut T,
        h: &H,
        adc: u8,
        value: Power,
    ) -> Result<()> {
        self.adc_control(tx, h, adc, Control::Power(value)).await
    }
    async fn adc_control<T: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut T,
        h: &H,
        adc: u8,
        control: Control,
    ) -> Result<()> {
        let mut path = self.recording.ok_or(STATE)?;
        let (reg, mask, bits) = control.field(adc)?;
        let i = usize::from(adc - 1);
        if path.analog & (1 << i) == 0 {
            return Err(STATE);
        }
        match control {
            Control::Gain(n) => path.gain[i] = n,
            Control::Power(p) => path.power[i / 2] = p,
        }
        let links = self.begin(tx, h)?;
        let result = Io::new(tx, h, links.tx).latch(reg, mask, bits).await;
        self.finish(h, result)?;
        self.recording = Some(path);
        Ok(())
    }
}
