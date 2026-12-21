//! Synopsys combo boot, CR calibration, USB tuning and crossbar.
//! linux: `phy-exynos-snps-usbdp.c`.
use crate::{
    Ack, Boot, Controller, Error, Fault, Invalid, Mux, Orientation, Result, State, UsbTune, Wait,
    ctrl::{change, latch, read, verify},
    regs::{combo as r, link as l, tca as t},
    wire::Pair,
};
use hw::{
    Diag, Fence, Hal, Mmio, Sleep,
    lifecycle::enter,
    wait::{Paced, delay},
};

impl<M: Mmio> Controller<'_, M> {
    fn reset_phy(&self, assert: bool) -> Result<()> {
        latch(&self.m.combo, r::PHY_RST_CTRL, 3, |v| {
            v.with(r::Reset::PHY_RESET, u32::from(assert))
                .with(r::Reset::PHY_RESET_OVRD_EN, 1)
        })
    }
    fn reset_pipe(&self, assert: bool) -> Result<()> {
        latch(&self.m.combo, r::PHY_RST_CTRL, 0x30, |v| {
            v.with(r::Reset::PIPE_LANE0_RESET_N, u32::from(!assert))
                .with(r::Reset::PIPE_LANE0_RESET_N_OVRD_EN, u32::from(assert))
        })
    }
    fn orient(&self) -> Result<()> {
        let flip = u32::from(self.port == Orientation::Cc2);
        change(&self.m.combo, r::TCA_CONFIG, |v| {
            v.with(r::Orientation::TYPEC_FLIP_INVERT, flip)
        })?;
        verify(&self.m.combo, r::TCA_CONFIG, 4, flip << 2)
    }
    // linux: phy_enable, config_mplla, dptx_reset, phy_initiate.
    async fn reset(&self, h: &(impl Hal + ?Sized)) -> Result<()> {
        let m = &self.m.combo;
        self.reset_pipe(true)?;
        self.reset_phy(true)?;
        change(m, r::PHY_CONFIG0, |v| v.with(r::Common::SS_MPLLA_SSC_EN, 1))?;
        change(m, r::DP_CONFIG12, |v| v.without(r::Lanes::TX_MPLL_EN))?;
        change(m, r::DP_CONFIG13, |v| {
            v.with(r::Tx::DISABLE, 15).with(r::Tx::RESET, 15)
        })?;
        change(m, r::PHY_CONFIG0, |v| v.with(r::Common::ANA_PWR_EN, 1))?;
        change(m, r::PHY_CONFIG2, |v| {
            v.without(r::Test::PHY_TEST_POWERDOWN)
        })?;
        change(m, r::PHY_CR_PARA_CON0, |v| v.with(r::Cr::SEL, 1))?;
        let rom = matches!(self.cfg.boot, Boot::Rom);
        change(m, r::PHY_SRAM_CON, |v| {
            v.without(r::Sram::EXT_LD_DONE)
                .with(r::Sram::BYPASS, u32::from(rom))
        })?;
        delay(h, self.cfg.timeouts.sram_setup).await;
        self.orient()?;
        h.fence(Fence::Full);
        delay(h, self.cfg.timeouts.combo_reset).await;
        self.reset_phy(false)?;
        self.reset_pipe(false)?;
        self.sram_ready(h, false).await
    }
    // linux: phy_enable. Receiver VCO and fixed TX resistance settings
    // precede the SRAM patch. These reset-time CR writes do not need ACK.
    async fn load(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        for addr in [0x31c5, 0x32c5] {
            self.cr_write(h, addr, 0x8000, Ack::Posted).await?;
        }
        for lane in 0..4 {
            self.cr_write(h, 0x402d + lane * 0x100, 1 << 13, Ack::Posted)
                .await?;
        }
        for first in [0x2021, 0x2022] {
            for index in 0..8 {
                self.cr_write(h, first + index * 3, 0x0200, Ack::Posted)
                    .await?;
            }
        }
        if let Boot::Ram { patch, ack } = self.cfg.boot {
            for word in patch {
                self.cr_write(h, word.address, word.data, ack).await?;
            }
            self.edge(h, true).await?;
            change(&self.m.combo, r::PHY_SRAM_CON, |v| {
                v.with(r::Sram::EXT_LD_DONE, 1)
            })?;
            self.edge(h, false).await?;
            self.sram_ready(h, true).await?;
        }
        Ok(())
    }
    // linux: additional_cr_reg_update.
    async fn calibrate(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let Pair { tx, rx } = Pair::for_port(self.port);
        let mut poll = Paced::start(h, Wait::Rx, self.cfg.timeouts.rx);
        loop {
            let status = self.cr_read(h, 0x303e + rx).await?;
            if status & 2 != 0 {
                poll.ready(());
                break;
            }
            poll.not_yet(status).await?;
        }
        self.cr_change(h, 0x10f0 + rx, 8, 0).await?;
        self.firmware = Some(self.cr_read(h, 0x2011).await?);
        self.cr_change(h, 0x22, 0x70, 0xf0).await?;
        self.cr_change(h, 0x10eb + tx, 0, 0xe).await?;
        for lane in 0..4 {
            self.cr_change(h, 0x301a + lane * 0x100, 0x70, 0xd0).await?;
        }
        Ok(())
    }
    // linux: tx_gen2_deemp_set. Apply link defaults before the external
    // overrides to retain custom Gen2 tuning on the first boot.
    fn gen2(&self) -> Result<()> {
        for (index, value) in [0x8c45, 0x0e45, 0x8d80, 0x0f80].into_iter().enumerate() {
            change(&self.m.link, l::LCSR_TX_DEEMPH.at(index, 4), |v| {
                l::Deemphasis((v.0 & !0x3_ffff) | value)
            })?;
        }
        Ok(())
    }
    // linux: phy_exynos_snps_usbdp_tune_each_cr. AFE_GAIN occupies
    // bits 3:0 of RX_EQ, below ATT_LVL at 6:4.
    pub(crate) async fn tune_usb(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let Pair { tx, rx } = Pair::for_port(self.port);
        let link = &self.m.link;
        for tune in self.cfg.usb {
            match *tune {
                UsbTune::Pre1(v) => {
                    self.cr_change(h, 0x1003 + tx, 0x3f, 0x40 | u16::from(v))
                        .await?;
                }
                UsbTune::Post1(v) => {
                    self.cr_change(h, 0x1003 + tx, 0x1f80, 0x2000 | u16::from(v) << 7)
                        .await?;
                }
                UsbTune::Main1(v) => {
                    self.cr_change(h, 0x1002 + tx, 0x3f0, 0x400 | u16::from(v) << 4)
                        .await?;
                }
                UsbTune::Pre2(v) => change(link, l::LCSR_TX_DEEMPH, |w| {
                    w.with(l::Deemphasis::PRE, u32::from(v))
                })?,
                UsbTune::Main2(v) => change(link, l::LCSR_TX_DEEMPH, |w| {
                    w.with(l::Deemphasis::MAIN, u32::from(v))
                })?,
                UsbTune::Post2(v) => change(link, l::LCSR_TX_DEEMPH, |w| {
                    w.with(l::Deemphasis::POST, u32::from(v))
                })?,
                UsbTune::Swing(v) => {
                    self.cr_change(h, 0x22, 0x70, 0x80 | u16::from(v) << 4)
                        .await?;
                }
                UsbTune::Attenuation(v) => {
                    self.cr_change(h, 0x301d + rx, 0x70, 0x80 | u16::from(v) << 4)
                        .await?;
                }
                UsbTune::Gain(v) => {
                    self.cr_change(h, 0x301d + rx, 15, 0x80 | u16::from(v))
                        .await?;
                }
                UsbTune::Boost(v) => {
                    self.cr_change(h, 0x301d + rx, 0, 0x80).await?;
                    self.cr_change(h, 0x301e + rx, 0x1f00, u16::from(v) << 8)
                        .await?;
                }
                UsbTune::RxTerm(v) => {
                    for lane in [rx, tx] {
                        self.cr_change(h, 0x301a + lane, 7, 8 | u16::from(v))
                            .await?;
                    }
                }
                UsbTune::TxTerm(v) => {
                    for lane in [tx, rx] {
                        self.cr_change(h, 0x301a + lane, 0x70, 0x80 | u16::from(v) << 4)
                            .await?;
                    }
                }
                UsbTune::Detect(v) => self.cr_change(h, 0x1029, 0x3ff, v).await?,
            }
        }
        Ok(())
    }
    /// Repeat per-port tuning after a USB link reset. End DP operation
    /// first because it uses the common voltage override.
    pub async fn retune_usb(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.running()?;
        if self.mux != Mux::Usb || !self.pipe {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.tune_usb(h).await;
        self.finish(h, r)
    }

    // linux: tca_ctrl_sync. Clear only the events owned by this request.
    async fn wait_switch(&self, h: &(impl Sleep + Diag + ?Sized), dp: bool) -> Result<()> {
        let cfg = self.cfg.timeouts;
        let (what, bound) = if dp {
            (Wait::Display, cfg.display)
        } else {
            (Wait::Crossbar, cfg.crossbar)
        };
        let mut poll = Paced::start(h, what, bound);
        loop {
            let sts = read(&self.m.tca, t::INTR_STS)?;
            if sts.is_set(t::Event::XA_TIMEOUT_EVT) {
                return poll.ready(Err(Fault::Crossbar.into()));
            }
            if sts.is_set(t::Event::XA_ACK_EVT) {
                return poll.ready(Ok(()));
            }
            poll.not_yet(sts.0).await?;
        }
    }
    // Return only the event sources this operation borrowed. A failed
    // readback leaves the saved levels available for stop.
    fn restore_events(&mut self) -> Result<()> {
        if let Some(saved) = self.saved_interrupts {
            let m = &self.m.tca;
            m.write(t::INTR_STS, t::Event(3));
            latch(m, t::INTR_EN, 3, |v| {
                t::Interrupt((v.0 & !3) | (saved.0 & 3))
            })?;
            self.saved_interrupts = None;
        }
        Ok(())
    }
    pub(crate) async fn switch(
        &mut self,
        h: &(impl Hal + ?Sized),
        mux: Mux,
        low_power: bool,
    ) -> Result<()> {
        self.orient()?;
        let m = &self.m.tca;
        change(m, t::CTRLSYNCMODE_CFG0, |v| {
            v.without(t::SyncMode::AUTO_SAFE_STATE)
        })?;
        m.write(t::INTR_STS, t::Event(3));
        let saved = read(m, t::INTR_EN)?;
        let req = read(m, t::TCPC)?
            .with(t::Tcpc::TCPC_MUX_CONTROL, mux as u32)
            .without(t::Tcpc::TCPC_CONNECTOR_ORIENTATION)
            .with(t::Tcpc::TCPC_LOW_POWER_EN, u32::from(low_power))
            .with(t::Tcpc::TCPC_VALID, 1);
        self.saved_interrupts = Some(saved);
        m.write(t::INTR_EN, t::Interrupt(saved.0 | 3));
        verify(m, t::INTR_EN, 3, 3)?;
        h.fence(Fence::Full);
        m.write(t::TCPC, req);
        let r = self
            .wait_switch(h, matches!(mux, Mux::Dp | Mux::UsbDp))
            .await;
        if r == Err(Error::Gone) {
            return r;
        }
        let cleanup = self.restore_events();
        if let Err(error) = r {
            // linux: tca_ctrl_sync restores source masks after the request.
            // Keep a failed transfer's original timeout or fault.
            hw::ignore(h, Wait::Release, cleanup);
            return Err(error);
        }
        cleanup?;
        self.mux = mux;
        Ok(())
    }
    /// Issue a low-power request for the current allocation. Caller
    /// quiesces any consumers affected by the transition.
    pub async fn low_power(&mut self, h: &(impl Hal + ?Sized), enable: bool) -> Result<()> {
        self.running()?;
        if !self.pipe {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.switch(h, self.mux, enable).await;
        self.finish(h, r)
    }
    pub(crate) async fn boot(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.reset(h).await?;
        self.load(h).await?;
        self.calibrate(h).await?;
        self.gen2()?;
        self.tune_usb(h).await?;
        self.switch(h, Mux::Usb, false).await
    }
    // linux: phy_exynos_snps_usbdp_phy_disable.
    pub(crate) fn combo_off(&mut self) -> Result<()> {
        // A cancelled crossbar wait may leave the completion events enabled.
        self.restore_events()?;
        let m = &self.m.combo;
        change(m, r::DP_CONFIG13, |v| {
            v.with(r::Tx::DISABLE, 15).with(r::Tx::RESET, 15)
        })?;
        change(m, r::DP_AUX_CONFIG0, |v| v.without(r::Aux::PWDNB))?;
        change(m, r::DP_CONFIG7, |v| v.without(r::Clock::REF_CLK_EN))?;
        self.reset_pipe(true)?;
        self.reset_phy(true)?;
        change(m, r::PHY_CONFIG2, |v| {
            v.with(r::Test::PHY_TEST_POWERDOWN, 1)
        })?;
        change(m, r::PHY_CONFIG0, |v| v.without(r::Common::ANA_PWR_EN))?;
        verify(m, r::PHY_CONFIG0, r::Common::ANA_PWR_EN.mask(), 0)
    }
}
