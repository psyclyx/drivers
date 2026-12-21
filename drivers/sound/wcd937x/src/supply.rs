//! Shared flyback, bias and buck. Both headphones share these
//! resources with the earpiece and auxiliary output.
//! linux: wcd-clsh.c wcd_clsh_state_hph_l and wcd_clsh_state_aux.
use crate::{
    Mode, Playback, Result, Timeouts,
    io::Io,
    regs::{
        ANA_HPH, ANA_RX_SUPPLIES, CLASSH_MODE_2, CLASSH_MODE_3, FLYBACK_VNEG_CTRL_1,
        FLYBACK_VNEG_CTRL_4, FLYBACK_VNEGDAC_CTRL_2, HPH_NEW_INT_PA_MISC2, HPH_PA_CTL1,
        RX_BIAS_FLYB_BUFF, RX_BIAS_HPH_LOWPOWER,
    },
};
use hw::{Diag, Sleep, wait::delay};
use soundwire::Bus;
impl<B: Bus + ?Sized, H: Sleep + Diag + ?Sized> Io<'_, B, H> {
    async fn flyback(&mut self, t: &Timeouts, on: bool) -> Result<()> {
        self.set(FLYBACK_VNEG_CTRL_1, 0xe0, 0xe0).await?;
        self.bits(ANA_RX_SUPPLIES, 0x40, on).await?;
        delay(self.h, t.flyback).await;
        self.set(FLYBACK_VNEGDAC_CTRL_2, 0xe0, 0xe0).await?;
        delay(self.h, t.buck).await;
        Ok(())
    }
    async fn buck(&mut self, t: &Timeouts, on: bool, tracking: bool) -> Result<()> {
        self.bits(ANA_RX_SUPPLIES, 0x80, on).await?;
        delay(self.h, t.buck).await;
        if tracking {
            self.set(CLASSH_MODE_3, 2, 0).await?;
        }
        self.write(CLASSH_MODE_2, 0x3a).await?;
        delay(self.h, t.buck).await;
        Ok(())
    }
    pub(crate) async fn power_up(&mut self, path: Playback, t: &Timeouts) -> Result<()> {
        let mode = path.mode;
        let hifi = mode.hifi();
        if path.aux_only() {
            self.bits(ANA_RX_SUPPLIES, 8, hifi).await?;
        } else {
            self.set(ANA_RX_SUPPLIES, 2, 0).await?;
        }
        self.bits(ANA_RX_SUPPLIES, 4, hifi).await?;
        self.set(FLYBACK_VNEG_CTRL_4, 0xf0, if hifi { 0x80 } else { 0x70 })
            .await?;
        if !path.aux_only() {
            self.set(FLYBACK_VNEGDAC_CTRL_2, 0xe0, 0xa0).await?;
            delay(self.h, t.flyback).await;
            self.set(CLASSH_MODE_3, 2, 2).await?;
            self.write(CLASSH_MODE_2, 0x1c).await?;
            if mode == Mode::HLoHiFi {
                self.steps(&[
                    (HPH_NEW_INT_PA_MISC2, 0x20, 0x20),
                    (RX_BIAS_HPH_LOWPOWER, 0xf0, 0xc0),
                    (HPH_PA_CTL1, 0x0e, 2),
                ])
                .await?;
            }
        }
        self.flyback(t, true).await?;
        self.set(RX_BIAS_FLYB_BUFF, 0x0f, 10).await?;
        self.set(RX_BIAS_FLYB_BUFF, 0xf0, 0xa0).await?;
        delay(self.h, t.flyback).await;
        if !path.aux_only() {
            self.bits(ANA_RX_SUPPLIES, 8, hifi).await?;
        }
        self.buck(t, true, mode.tracking()).await?;
        if !path.aux_only() {
            self.set(ANA_HPH, 0x0c, mode.hph()).await?;
        }
        Ok(())
    }
    pub(crate) async fn power_down(&mut self, path: Playback, t: &Timeouts) -> Result<()> {
        if path.aux_only() {
            self.buck(t, false, path.mode.tracking()).await?;
            self.flyback(t, false).await?;
        } else {
            self.set(ANA_HPH, 0x0c, 0).await?;
            self.flyback(t, false).await?;
            self.buck(t, false, false).await?;
            self.steps(&[
                (HPH_NEW_INT_PA_MISC2, 0x20, 0),
                (RX_BIAS_HPH_LOWPOWER, 0xf0, 0x80),
                (HPH_PA_CTL1, 0x0e, 6),
            ])
            .await?;
        }
        self.steps(&[
            (ANA_RX_SUPPLIES, 4, 0),
            (FLYBACK_VNEG_CTRL_4, 0xf0, 0x70),
            (ANA_RX_SUPPLIES, 0x0a, 0),
        ])
        .await
    }
}
