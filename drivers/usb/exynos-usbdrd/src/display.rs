//! DisplayPort Alt Mode on the shared PHY.
//! linux: `display/samsung/cal_9865/dp_reg.c` dpphy_reg_init,
//! dpphy_reg_reset_mpllb, dpphy_reg_set_lanes and dp_hw_set_lane_map_config.
use crate::{
    Ack, Controller, Invalid, Mux, Reference, Result, State, Unsupported, Wait,
    ctrl::change,
    regs::combo as r,
    wire::{Pair, equalizer, mpllb},
};
use dp::{Drive, Lanes, Link, alt::Pin};
use hw::{Diag, Hal, Mmio, Sleep, lifecycle::enter, wait};

/// Negotiated connector and link parameters. The crossbar reservation
/// can be wider than the active logical link after fallback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Display {
    /// Physical assignment from the Type-C mode manager.
    pub pin: Pin,
    /// Link settings chosen by the source.
    pub link: Link,
    /// Double the PLL charge-pump bias during the initial switch.
    pub boost: bool,
}
impl Display {
    /// Crossbar request for the physical allocation.
    #[must_use]
    pub const fn mux(self) -> Mux {
        match self.pin {
            Pin::C | Pin::E => Mux::Dp,
            Pin::D | Pin::F => Mux::UsbDp,
        }
    }
    fn mask(self) -> u32 {
        u32::from(self.pin.lanes().mask())
    }
    fn width(self) -> u32 {
        if self.pin.lanes() == Lanes::Four {
            255
        } else {
            15
        }
    }
}

impl<M: Mmio> Controller<'_, M> {
    /// Last configured physical allocation and active link.
    pub const fn display(&self) -> Option<Display> {
        self.display
    }

    // linux: dpphy_reg_wait_config12_tx_ack.
    async fn tx_idle(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        wait::field(
            h,
            Wait::TxAck,
            &self.m.combo,
            r::DP_CONFIG12,
            r::Lanes::TX_ACK,
            0,
            self.cfg.timeouts.tx,
        )
        .await?;
        Ok(())
    }
    async fn update_tx(&self, h: &(impl Sleep + Diag + ?Sized), cfg: Display) -> Result<()> {
        let m = &self.m.combo;
        change(m, r::DP_CONFIG12, |v| v.with(r::Lanes::TX_REQ, cfg.mask()))?;
        wait::field(
            h,
            Wait::TxRequest,
            m,
            r::DP_CONFIG12,
            r::Lanes::TX_REQ,
            0,
            self.cfg.timeouts.tx,
        )
        .await?;
        self.tx_idle(h).await
    }
    async fn reset_tx(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let m = &self.m.combo;
        change(m, r::DP_CONFIG13, |v| v.with(r::Tx::RESET, 15))?;
        change(m, r::DP_CONFIG11, |v| v.with(r::Power::TX_PSTATE, 255))?;
        change(m, r::DP_CONFIG13, |v| v.without(r::Tx::RESET))?;
        change(m, r::DP_CONFIG13, |v| v.with(r::Tx::DISABLE, 15))?;
        self.tx_idle(h).await?;
        change(m, r::DP_CONFIG19, |v| v.with(r::Alt::DPALT_DISABLE_ACK, 1))
    }
    async fn mpll_power(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        cfg: Display,
        on: bool,
    ) -> Result<()> {
        let m = &self.m.combo;
        let (mask, width) = if on {
            (cfg.mask(), cfg.width())
        } else {
            (0, 0)
        };
        change(m, r::DP_CONFIG12, |v| v.with(r::Lanes::TX_MPLL_EN, mask))?;
        change(m, r::DP_CONFIG11, |v| v.with(r::Power::TX_PSTATE, !width))?;
        self.update_tx(h, cfg).await
    }
    fn program_mpll(&self, cfg: Display) -> Result<()> {
        let m = &self.m.combo;
        let p = mpllb(cfg.link.rate, cfg.link.spread);
        m.write(
            r::DP_CONFIG1,
            r::Charge(0)
                .with(r::Charge::INT, 14)
                .with(r::Charge::INT_GS, p.integral)
                .with(r::Charge::PROP, p.prop)
                .with(r::Charge::PROP_GS, 127),
        );
        m.write(
            r::DP_CONFIG2,
            r::Divider(0)
                .with(r::Divider::DIV5_CLK_EN, 1)
                .with(r::Divider::UPDATE, 1)
                .with(r::Divider::FRACN_EN, 1)
                .with(r::Divider::DEN, 1),
        );
        m.write(
            r::DP_CONFIG3,
            r::Fraction(0).with(r::Fraction::QUOT, p.quotient),
        );
        m.write(
            r::DP_CONFIG4,
            r::Oscillator(0)
                .with(r::Oscillator::FREQ_VCO, p.vco)
                .with(r::Oscillator::MULTIPLIER, p.multiplier)
                .with(r::Oscillator::PMIX_EN, 1)
                .with(r::Oscillator::SSC_EN, u32::from(cfg.link.spread)),
        );
        m.write(r::DP_CONFIG5, p.peak);
        m.write(r::DP_CONFIG6, p.step);
        change(m, r::DP_CONFIG7, |v| {
            r::Clock(v.0 & !0x7f)
                .with(r::Clock::TX_CLK_DIV, p.div)
                .with(r::Clock::V2I, p.v2i)
        })?;
        change(m, r::DP_CONFIG7, |v| v.with(r::Clock::REF_CLK_EN, 1))?;
        change(m, r::DP_CONFIG17, |v| v.with(r::Dcc::BYPASS, 15))
    }
    // dpphy_reg_set_lane_tx_level and dpphy_reg_usb_tune_reset change
    // shared calibration. Save the actual settings, including untouched
    // reset defaults, once per reservation across all training retries.
    fn shared(&self, cfg: Display) -> [Option<u16>; 10] {
        let four = cfg.mux() == Mux::Dp;
        let tx = Pair::for_port(self.port).tx;
        [
            Some(0x22),
            Some(0x1002),
            Some(0x10eb),
            Some(0x1005),
            Some(0x1105),
            four.then_some(0x1205),
            four.then_some(0x1305),
            (four && tx != 0).then_some(0x1002 + tx),
            four.then_some(0x1003 + tx),
            cfg.boost.then_some(0x5c),
        ]
    }
    async fn configure(&mut self, h: &(impl Hal + ?Sized), cfg: Display) -> Result<()> {
        if let Some(prior) = self.display {
            self.mpll_power(h, prior, false).await?;
        } else {
            if cfg.mux() == Mux::Dp {
                self.detach()?;
            }
            for (i, addr) in self.shared(cfg).into_iter().enumerate() {
                if let Some(reg) = addr {
                    self.saved_cr[i] = self.cr_read(h, reg).await?;
                }
            }
        }
        change(&self.m.combo, r::DP_AUX_CONFIG0, |v| {
            v.with(r::Aux::PWDNB, 1)
        })?;
        self.reset_tx(h).await?;
        if cfg.boost && self.display.is_none() {
            self.cr_change(h, 0x5c, 0x700, 0x400).await?;
            self.cr_change(h, 0x5c, 7, 4).await?;
        }
        self.program_mpll(cfg)?;
        wait::delay(h, self.cfg.timeouts.display_guard).await;
        self.switch(h, cfg.mux(), false).await?;
        let m = &self.m.combo;
        change(m, r::DP_CONFIG13, |v| v.with(r::Tx::DISABLE, !cfg.mask()))?;
        change(m, r::DP_CONFIG19, |v| v.without(r::Alt::DPALT_DISABLE_ACK))?;
        change(m, r::DP_CONFIG12, |v| {
            v.with(r::Lanes::TX_WIDTH, cfg.width())
        })?;
        change(m, r::DP_CONFIG12, |v| {
            v.with(r::Lanes::TX_MPLL_EN, cfg.mask())
        })?;
        self.update_tx(h, cfg).await?;
        if self.display.is_some() {
            self.mpll_power(h, cfg, true).await?;
        }
        self.display = Some(cfg);
        self.display_active = false;
        Ok(())
    }
    // linux: dp_reg_set_data_path. LINK has switched to the locked
    // serializer clock and enabled READY and CLOCK. Finish the TX state
    // update before LINK enables DATA. Only RBR uses DCC bypass.
    async fn activate(&mut self, h: &(impl Sleep + Diag + ?Sized), cfg: Display) -> Result<()> {
        let m = &self.m.combo;
        change(m, r::DP_CONFIG11, |v| {
            v.with(r::Power::TX_PSTATE, !cfg.width())
        })?;
        self.update_tx(h, cfg).await?;
        if cfg.link.rate != dp::Rate::Rbr {
            change(m, r::DP_CONFIG17, |v| v.without(r::Dcc::BYPASS))?;
        }
        if cfg.mux() == Mux::Dp {
            // linux: dpphy_reg_usb_tune_reset. Remove the USB overrides
            // from the physical TX lane before four-lane training.
            let tx = Pair::for_port(self.port).tx;
            self.cr_change(h, 0x1003 + tx, 0x3f80, 0x34 << 7).await?;
            self.cr_change(h, 0x1002 + tx, 0x7f0, 10 << 4).await?;
        }
        self.display_active = true;
        Ok(())
    }
    /// Prepare AUX, crossbar, serializer width and PLL. Repeat for a
    /// link-rate or lane-count change. Switch the source to its oscillator
    /// beforehand, check PLL lock afterward and enable serializer clocks
    /// before [`Self::activate_dp`]. Quiesce USB traffic during reallocation.
    /// Use [`Self::leave_dp`] before changing the physical pin assignment.
    pub async fn configure_dp(&mut self, h: &(impl Hal + ?Sized), cfg: Display) -> Result<()> {
        self.running()?;
        if !self.pipe
            || self
                .display
                .is_some_and(|d| d.pin != cfg.pin || d.boost != cfg.boost)
        {
            return Err(Invalid::State.into());
        }
        if cfg.link.lanes > cfg.pin.lanes() {
            return Err(Invalid::Lanes.into());
        }
        if self.cfg.reference != Reference::Mhz19_2 {
            return Err(Unsupported::Reference.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.configure(h, cfg).await;
        self.finish(h, r)
    }

    /// Apply the post-lock lane power state and DCC settings. Call once
    /// after each [`Self::configure_dp`] and before enabling link data.
    pub async fn activate_dp(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.running()?;
        let cfg = self.display.ok_or(Invalid::State)?;
        if self.display_active {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let result = self.activate(h, cfg).await;
        self.finish(h, result)
    }

    // linux: dpphy_reg_set_lane_tx_level. Orientation is handled by the
    // crossbar. The source and the EQ registers use logical lane order.
    async fn train(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        dp: Display,
        drive: [Drive; 4],
    ) -> Result<()> {
        let m = &self.m.combo;
        for lane in 0..dp.pin.lanes() as u16 {
            let level = if lane < dp.link.lanes as u16 {
                drive[usize::from(lane)]
            } else {
                Drive::ZERO
            };
            let eq = equalizer(dp.link.rate, level);
            let shift = 8 * lane;
            for (reg, value) in [
                (r::DP_CONFIG8, eq.main),
                (r::DP_CONFIG10, 0),
                (r::DP_CONFIG9, eq.post),
            ] {
                change(m, reg, |old| {
                    (old & !(63 << shift)) | u32::from(value) << shift
                })?;
            }
            self.cr_write(h, 0x22, 0xd0, Ack::Required).await?;
            self.cr_write(h, 0x1005 + 0x100 * lane, eq.boost, Ack::Required)
                .await?;
            self.cr_write(h, 0x1002, 0x180, Ack::Required).await?;
            self.cr_write(h, 0x10eb, 0, Ack::Required).await?;
        }
        Ok(())
    }
    /// Program the training levels from the sink's latest adjustment
    /// request. Unused DP lanes receive the minimum drive.
    pub async fn drive(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        levels: [Drive; 4],
    ) -> Result<()> {
        self.running()?;
        let dp = self.display.ok_or(Invalid::State)?;
        if !self.display_active {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.train(h, dp, levels).await;
        self.finish(h, r)
    }

    /// Drop the DP reservation and restore USB and its calibration. Stop
    /// the video, audio and AUX consumers and select the source oscillator
    /// first.
    pub async fn leave_dp(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.running()?;
        let dp = self.display.ok_or(Invalid::State)?;
        enter(h, &mut self.state, State::Configuring);
        let r = async {
            self.mpll_power(h, dp, false).await?;
            self.reset_tx(h).await?;
            change(&self.m.combo, r::DP_AUX_CONFIG0, |v| {
                v.without(r::Aux::PWDNB)
            })?;
            change(&self.m.combo, r::DP_CONFIG7, |v| {
                v.without(r::Clock::REF_CLK_EN)
            })?;
            self.switch(h, Mux::Usb, false).await?;
            if dp.mux() == Mux::Dp {
                self.attach()?;
            }
            for (i, addr) in self.shared(dp).into_iter().enumerate() {
                if let Some(reg) = addr {
                    self.cr_write(h, reg, self.saved_cr[i], Ack::Required)
                        .await?;
                }
            }
            self.display = None;
            self.display_active = false;
            Ok(())
        }
        .await;
        self.finish(h, r)
    }
}
