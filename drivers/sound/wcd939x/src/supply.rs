//! Shared flyback, bias and buck of the output amplifiers.
//! linux: wcd-clsh.c wcd_clsh_state_hph_l and wcd_clsh_state_ear.
use crate::{
    Mode, Result, Timeouts,
    io::Io,
    regs::{
        CLASSH_MODE_2, CLASSH_MODE_3, HPH, HPH_PA_CTL1, PA_MISC2, RX_BIAS_FLYB_BUFF,
        RX_BIAS_HPH_LOWPOWER, RX_SUPPLIES, VNEG_CTRL_1, VNEG_CTRL_4, VNEGDAC_CTRL_2,
    },
};
use hw::{Diag, Sleep, wait::delay};
use soundwire::Bus;
impl<B: Bus + ?Sized, H: Sleep + Diag + ?Sized> Io<'_, B, H> {
    async fn flyback(&mut self, t: &Timeouts, on: bool) -> Result<()> {
        self.set(VNEG_CTRL_1, 0xe0, 0xe0).await?;
        self.bits(RX_SUPPLIES, 0x40, on).await?;
        delay(self.h, t.flyback).await;
        self.set(VNEGDAC_CTRL_2, 0xe0, 0xe0).await?;
        delay(self.h, t.buck).await;
        Ok(())
    }
    async fn buck(&mut self, t: &Timeouts, on: bool, tracking: bool) -> Result<()> {
        self.bits(RX_SUPPLIES, 0x80, on).await?;
        delay(self.h, t.buck).await;
        if tracking {
            self.set(CLASSH_MODE_3, 2, 0).await?;
        }
        self.write(CLASSH_MODE_2, 0x3a).await?;
        delay(self.h, t.buck).await;
        Ok(())
    }
    pub(crate) async fn power_up(&mut self, mode: Mode, t: &Timeouts) -> Result<()> {
        let hifi = mode.hifi();
        self.set(RX_SUPPLIES, 2, 0).await?;
        self.bits(RX_SUPPLIES, 4, hifi).await?;
        self.set(VNEG_CTRL_4, 0xf0, if hifi { 0x80 } else { 0x70 })
            .await?;
        self.set(VNEGDAC_CTRL_2, 0xe0, 0xa0).await?;
        delay(self.h, t.flyback).await;
        self.set(CLASSH_MODE_3, 2, 2).await?;
        self.write(CLASSH_MODE_2, 0x1c).await?;
        if matches!(mode, Mode::HLoHiFi | Mode::AbLoHiFi) {
            self.steps(&[
                (PA_MISC2, 0x20, 0x20),
                (RX_BIAS_HPH_LOWPOWER, 0xf0, 0xc0),
                (HPH_PA_CTL1, 0x0e, 2),
            ])
            .await?;
        }
        self.flyback(t, true).await?;
        self.set(RX_BIAS_FLYB_BUFF, 0x0f, 10).await?;
        self.set(RX_BIAS_FLYB_BUFF, 0xf0, 0xa0).await?;
        delay(self.h, t.flyback).await;
        self.bits(RX_SUPPLIES, 8, hifi).await?;
        self.buck(t, true, mode.tracking()).await?;
        self.set(HPH, 0x0c, mode.level()).await
    }
    pub(crate) async fn power_down(&mut self, t: &Timeouts) -> Result<()> {
        self.set(HPH, 0x0c, 0).await?;
        self.flyback(t, false).await?;
        self.buck(t, false, false).await?;
        self.steps(&[
            (PA_MISC2, 0x20, 0),
            (RX_BIAS_HPH_LOWPOWER, 0xf0, 0x80),
            (HPH_PA_CTL1, 0x0e, 6),
            (RX_SUPPLIES, 4, 0),
            (VNEG_CTRL_4, 0xf0, 0x70),
            (RX_SUPPLIES, 0x0a, 0),
        ])
        .await
    }
}
