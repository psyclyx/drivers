//! Analog trim, PLL sequencing and lane power. linux:
//! dsim_reg_set_clocks, dsim_reg_enable_lane_phy and dsim_reg_enable_pll.
use crate::{
    Clock, Controller, Error, Fault, Result, Wait, clock, read,
    regs::{
        ANA_CON0, ANA_CON1, ANA_CON2, ANA_CON3, BIAS_CON, CLK_CTRL, DATA_CON0,
        DISP_DPU_MIPI_PHY_CON, ESC_EN, GNR_CON0, GNR_CON1, INTSRC, MC_DESKEW_CON0, PHY_ENABLE,
        PLL_CON, PLL_EN, PLL_STAT0, TIME_CON0, TIME_CON1, TIME_CON2, TIME_CON3, TIME_CON4,
    },
    update,
};
use hw::{Diag, Field, Mmio, Sleep, wait};
const TRIM: [u32; 6] = [0x10, 0x110, 0x3223, 0, 0x200, 2];
const PLL: [u32; 10] = [0, 0, 0, 0, 0, 0x500, 0x8e, 0x3d40, 0x1e00, 0x1300];

impl<M: Mmio, P: Mmio, B: Mmio, S: Mmio> Controller<M, P, B, S> {
    pub(crate) fn phy_reset(&self, release: bool) -> Result<()> {
        let mask = 1 << (self.cfg.instance as u8);
        update(
            &self.sys,
            DISP_DPU_MIPI_PHY_CON,
            mask,
            if release { mask } else { 0 },
        )
    }
    fn lane(&self, lane: usize, esc: u8) -> Result<()> {
        let mbps = self.cfg.clock.mbps;
        let times = clock::timing(mbps, esc, lane == 0)?;
        let regs = [TIME_CON0, TIME_CON1, TIME_CON2, TIME_CON3, TIME_CON4];
        for i in [4, 0, 1, 2, 3] {
            self.phy.write(regs[i].at(lane, 0x100), times[i]);
        }
        if lane == 0 {
            self.phy.write(MC_DESKEW_CON0, u32::from(mbps >= 1500));
        }
        self.phy.write(GNR_CON0.at(lane, 0x100), 0);
        self.phy.write(GNR_CON1.at(lane, 0x100), 0x1334);
        self.phy.write(ANA_CON0.at(lane, 0x100), 0x7122);
        self.phy.write(
            ANA_CON1.at(lane, 0x100),
            u32::from(lane == 0 && self.cfg.swap_clk) << 12,
        );
        self.phy
            .write(ANA_CON2.at(lane, 0x100), u32::from(lane == 0) * 2);
        self.phy.write(ANA_CON3.at(lane, 0x100), 0);
        let invert = self.cfg.invert & (1 << lane) != 0;
        update(
            &self.phy,
            DATA_CON0.at(lane, 0x100),
            2,
            u32::from(invert) << 1,
        )
    }
    pub(crate) fn fraction(&self, clock: Clock) -> Result<()> {
        update(&self.phy, PLL_CON.at(2, 4), 0x3ff, u32::from(clock.pll.m))?;
        self.phy
            .write(PLL_CON.at(1, 4), u32::from(clock.pll.k.cast_unsigned()));
        Ok(())
    }
    pub(crate) async fn power_on(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let p = &self.phy;
        let c = self.cfg.clock;
        let (div, esc) = clock::escape(c.mbps, c.escape)?;
        for (i, v) in TRIM.into_iter().enumerate() {
            self.bias.write(BIAS_CON.at(i, 4), v);
        }
        for (i, v) in PLL.into_iter().enumerate() {
            p.write(PLL_CON.at(i, 4), v);
        }
        if (u32::from(c.mbps) << c.pll.s) < 3000 {
            update(p, PLL_CON.at(5, 4), 4, 4)?;
        }
        update(&self.m, CLK_CTRL, ESC_EN | 255, ESC_EN | u32::from(div))?;
        if let Some(d) = c.dither {
            let [feed, ratio, afc, filter] = d.words()?;
            p.write(PLL_CON.at(3, 4), ratio);
            update(p, PLL_CON.at(5, 4), 0x33, filter)?;
            update(p, PLL_CON.at(4, 4), 0xfd1f, afc)?;
            update(p, PLL_CON.at(2, 4), 0x3000, feed)?;
        }
        for lane in 0..5 {
            self.lane(lane, esc)?;
        }
        p.write(PLL_CON.at(1, 4), u32::from(c.pll.k.cast_unsigned()));
        update(
            p,
            PLL_CON,
            0x73f,
            u32::from(c.pll.p) | u32::from(c.pll.s) << 8,
        )?;
        update(p, PLL_CON.at(2, 4), 0x3ff, u32::from(c.pll.m))?;
        update(p, PLL_CON.at(6, 4), 0xf00, 3 << 8)?;
        p.write(PLL_CON.at(7, 4), 500 * u32::from(c.pll.p));
        self.m.write(INTSRC, 1 << 31);
        self.pll(h, true).await?;
        self.lanes(h, true).await
    }
    pub(crate) async fn power_off(&self, h: &(impl Sleep + Diag + ?Sized), data: u8) -> Result<()> {
        self.set_lanes(h, data, false).await?;
        update(&self.m, CLK_CTRL, ESC_EN | 0x1fff, 0xff)?;
        update(&self.phy, PLL_CON.at(4, 4), 1 << 11, 0)?;
        self.pll(h, false).await
    }
    async fn pll(&self, h: &(impl Sleep + Diag + ?Sized), on: bool) -> Result<()> {
        update(&self.phy, PLL_CON, PLL_EN, if on { PLL_EN } else { 0 })?;
        if (read(&self.phy, PLL_CON)? & PLL_EN != 0) != on {
            return Err(Error::Device(Fault::Pll));
        }
        wait::bit(
            h,
            Wait::Pll,
            &self.phy,
            PLL_STAT0,
            Field::<u32>::bit(0),
            on,
            self.cfg.timeouts.phy,
        )
        .await?;
        Ok(())
    }
    async fn lanes(&self, h: &(impl Sleep + Diag + ?Sized), on: bool) -> Result<()> {
        self.set_lanes(h, self.cfg.mode.link.lanes, on).await
    }
    async fn set_lanes(&self, h: &(impl Sleep + Diag + ?Sized), data: u8, on: bool) -> Result<()> {
        for lane in 0..=usize::from(data) {
            update(
                &self.phy,
                GNR_CON0.at(lane, 0x100),
                PHY_ENABLE,
                u32::from(on),
            )?;
        }
        for lane in 0..=usize::from(data) {
            wait::bit(
                h,
                Wait::Lane,
                &self.phy,
                GNR_CON0.at(lane, 0x100),
                Field::<u32>::bit(1),
                on,
                self.cfg.timeouts.phy,
            )
            .await?;
        }
        Ok(())
    }
}
