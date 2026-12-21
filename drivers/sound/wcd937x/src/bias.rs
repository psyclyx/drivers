//! Arbitration between external microphones, recording and headset detection.
//! linux: wcd937x_micbias_control, wcd937x_mbhc_micb_adjust_voltage.
use crate::{
    Controller, Error, Invalid, Result,
    io::{Byte, Io},
    regs::{
        ANA_MICB1, ANA_MICB2, ANA_MICB3, DIGITAL_CDC_ANA_CLK_CTL, DIGITAL_CDC_DIG_CLK_CTL,
        MICB1_TEST_CTL_2,
    },
};
use hw::{Diag, Sleep, wait::delay};
use soundwire::Bus;
/// Microphone bias supply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Bias {
    /// MICB1.
    One = 0,
    /// MICB2.
    Two = 1,
    /// MICB3.
    Three = 2,
}

impl Bias {
    pub(crate) const ALL: [Self; 3] = [Self::One, Self::Two, Self::Three];
    pub(crate) const fn reg(self) -> Byte {
        match self {
            Self::One => ANA_MICB1,
            Self::Two => ANA_MICB2,
            Self::Three => ANA_MICB3,
        }
    }
}
/// Requested microphone voltage source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum BiasMode {
    /// No drive.
    Off = 0,
    /// Low-current pull-up.
    PullUp = 0x80,
    /// Regulated bias.
    On = 0x40,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Votes {
    pub(crate) external: BiasMode,
    pub(crate) capture: bool,
    pub(crate) headset: BiasMode,
}
impl Votes {
    pub(crate) const OFF: Self = Self {
        external: BiasMode::Off,
        capture: false,
        headset: BiasMode::Off,
    };
    pub(crate) const fn resolve(self) -> BiasMode {
        match (self.external, self.headset) {
            _ if self.capture => BiasMode::On,
            (BiasMode::On, _) | (_, BiasMode::On) => BiasMode::On,
            (BiasMode::PullUp, _) | (_, BiasMode::PullUp) => BiasMode::PullUp,
            _ => BiasMode::Off,
        }
    }
}
/// Hardware VOUT_CTL code, rounded down to the next 50 mV step.
pub const fn voltage(mv: u16) -> Result<u8> {
    if mv < 1000 || mv > 2850 {
        return Err(Error::Invalid(Invalid::Bias));
    }
    Ok(((mv - 1000) / 50) as u8)
}
pub(crate) async fn change_voltage<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut Io<'_, B, H>,
    supply: Bias,
    mv: u16,
    t: core::time::Duration,
) -> Result<()> {
    let reg = supply.reg();
    let code = voltage(mv)?;
    let old = io.read(reg).await?;
    if old & 0x3f == code {
        return Ok(());
    }
    let active = old & 0xc0 == BiasMode::On as u8;
    if active {
        io.set(reg, 0xc0, BiasMode::PullUp as u8).await?;
    }
    io.set(reg, 0x3f, code).await?;
    if active {
        io.set(reg, 0xc0, BiasMode::On as u8).await?;
        delay(io.h, t).await;
    }
    Ok(())
}
impl Controller {
    /// Effective bias after arbitration.
    pub const fn bias_mode(&self, supply: Bias) -> BiasMode {
        self.bias[supply as usize].resolve()
    }
    /// Configured regulated voltage after quantization.
    pub const fn bias_mv(&self, supply: Bias) -> u16 {
        if matches!(supply, Bias::Two) && matches!(self.jack, crate::Jack::Boosted) {
            crate::headset::BOOST
        } else {
            self.cfg.micbias_mv[supply as usize] / 50 * 50
        }
    }
    /// Set an idempotent external vote. A capture or headset request
    /// can keep the supply active after this vote is released.
    pub async fn set_bias<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        supply: Bias,
        mode: BiasMode,
    ) -> Result<()> {
        let links = self.begin(tx, h)?;
        let votes = Votes {
            external: mode,
            ..self.bias[supply as usize]
        };
        let result = self
            .vote(&mut Io::new(tx, h, links.tx), supply, votes)
            .await;
        self.finish(h, result)
    }
    /// Switch an active supply to pull-up while changing its setpoint.
    /// Mute users of this microphone before a live voltage change.
    pub async fn adjust_voltage<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        supply: Bias,
        mv: u16,
    ) -> Result<()> {
        voltage(mv)?;
        if supply == Bias::Two && self.jack == crate::Jack::Boosted {
            return Err(crate::error::BUSY);
        }
        let links = self.begin(tx, h)?;
        let result = change_voltage(
            &mut Io::new(tx, h, links.tx),
            supply,
            mv,
            self.cfg.timeouts.voltage,
        )
        .await;
        if result.is_ok() {
            self.cfg.micbias_mv[supply as usize] = mv;
        }
        self.finish(h, result)
    }
    pub(crate) async fn vote<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Io<'_, B, H>,
        supply: Bias,
        votes: Votes,
    ) -> Result<()> {
        let old = self.bias_mode(supply);
        let new = votes.resolve();
        if old != new {
            if new == BiasMode::On {
                io.set(DIGITAL_CDC_DIG_CLK_CTL, 0xf0, 0xf0).await?;
                io.set(DIGITAL_CDC_ANA_CLK_CTL, 0x10, 0x10).await?;
                for i in 0..3 {
                    io.set(MICB1_TEST_CTL_2.at(i, 3), 1, 1).await?;
                }
            }
            io.set(supply.reg(), 0xc0, new as u8).await?;
            if new == BiasMode::On {
                delay(io.h, self.cfg.timeouts.sleep).await;
            }
        }
        self.bias[supply as usize] = votes;
        if old == BiasMode::On && new != old {
            self.release_clocks(io).await?;
        }
        Ok(())
    }
    pub(crate) async fn release_clocks<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut Io<'_, B, H>,
    ) -> Result<()> {
        if self.bias.iter().any(|b| b.resolve() == BiasMode::On)
            || self.recording.is_some_and(|c| c.analog != 0)
        {
            return Ok(());
        }
        io.set(DIGITAL_CDC_ANA_CLK_CTL, 0x10, 0).await?;
        let active = if self.recording.is_some() { 0x80 } else { 0 };
        io.set(DIGITAL_CDC_DIG_CLK_CTL, 0xf0, active).await
    }
}
