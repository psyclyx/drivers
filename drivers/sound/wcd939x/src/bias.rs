//! Microphone supplies shared by recording and other users.
//! linux: wcd939x_micbias_control, wcd939x_mbhc_micb_adjust_voltage.
use crate::{
    Controller, Error, Invalid, Result,
    io::{Byte, Io},
    regs::{
        CDC_ANA_CLK_CTL, CDC_ANA_TX_CLK_CTL, CDC_DIG_CLK_CTL, MICB1, MICB1_TEST_CTL_2, MICB2,
        MICB3, MICB4,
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
    /// MICB4.
    Four = 3,
}
impl Bias {
    /// All supplies in register order.
    pub const ALL: [Self; 4] = [Self::One, Self::Two, Self::Three, Self::Four];
    pub(crate) const fn reg(self) -> Byte {
        match self {
            Self::One => MICB1,
            Self::Two => MICB2,
            Self::Three => MICB3,
            Self::Four => MICB4,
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
    pub(crate) headset: bool,
}
impl Votes {
    pub(crate) const OFF: Self = Self {
        external: BiasMode::Off,
        capture: false,
        headset: false,
    };
    pub(crate) const fn resolve(self) -> BiasMode {
        if self.capture || self.headset {
            BiasMode::On
        } else {
            self.external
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
impl Controller {
    /// Effective bias after arbitration.
    pub const fn bias_mode(&self, supply: Bias) -> BiasMode {
        self.bias[supply as usize].resolve()
    }
    /// Set an idempotent external vote. A recording can keep the
    /// supply active after this vote is released.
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
        let code = voltage(mv)?;
        let links = self.begin(tx, h)?;
        let live = self.bias_mode(supply) == BiasMode::On;
        let settle = self.cfg.timeouts.voltage;
        let result = async {
            let mut io = Io::new(tx, h, links.tx);
            let reg = supply.reg();
            if io.read(reg).await? & 0x3f == code {
                return Ok(());
            }
            if live {
                io.set(reg, 0xc0, BiasMode::PullUp as u8).await?;
            }
            io.set(reg, 0x3f, code).await?;
            if live {
                io.set(reg, 0xc0, BiasMode::On as u8).await?;
                delay(h, settle).await;
            }
            Ok(())
        }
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
                io.set(CDC_DIG_CLK_CTL, 0xf0, 0xf0).await?;
                io.set(CDC_ANA_CLK_CTL, 0x10, 0x10).await?;
                io.set(CDC_ANA_TX_CLK_CTL, 1, 1).await?;
                for i in 0..4 {
                    io.set(MICB1_TEST_CTL_2.at(i, 3), 7, 1).await?;
                }
            }
            io.set(supply.reg(), 0xc0, new as u8).await?;
            if new == BiasMode::On {
                delay(io.h, self.cfg.timeouts.bias_on).await;
            }
        }
        self.bias[supply as usize] = votes;
        Ok(())
    }
}
