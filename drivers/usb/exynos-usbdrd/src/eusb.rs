//! USB block controller, PIPE link handoff and eUSB PHY.
use crate::{
    Controller, Invalid, Result, State,
    ctrl::{change, latch, read, verify},
    regs::{blk as b, debug, eusb as e},
};
use hw::{Fence, Hal, Mmio, Sleep, lifecycle::enter, wait::delay};

impl<M: Mmio> Controller<'_, M> {
    // linux: exynos-usb-blkcon.c exynos_usbcon_init_link.
    pub(crate) async fn init_link(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        let m = &self.m.blk;
        let t = self.cfg.timeouts;
        let link = read(m, b::LINKCTRL)?
            .with(b::LinkCtrl::DIS_BVALID_QACT, 1)
            .with(b::LinkCtrl::DIS_VBUSVALID_QACT, 1)
            .with(b::LinkCtrl::DIS_ID0_QACT, 1)
            .with(b::LinkCtrl::DIS_LINKGATE_QACT, 1)
            .without(b::LinkCtrl::FORCE_QACT);
        delay(h, t.qact).await;
        m.write(b::LINKCTRL, link);
        delay(h, t.qact).await;
        m.write(
            b::LINKCTRL,
            link.with(b::LinkCtrl::FORCE_QACT, 1)
                .with(b::LinkCtrl::BUS_FILTER_BYPASS, 15),
        );
        let bit = b::Clock::LINK_SW_RST;
        latch(m, b::LINK_CLKRST, bit.mask(), |clk| clk.with(bit, 1))?;
        h.fence(Fence::Full);
        self.link_reset = Some(h.now() + t.reset);
        self.finish_link_reset(h).await?;
        self.session(true)?;
        self.setup_assist()
    }

    /// A link software reset still owns the clock and link registers.
    /// After cancellation use [`Self::stop`] to finish it.
    pub const fn link_reset_pending(&self) -> bool {
        self.link_reset.is_some()
    }
    pub(crate) async fn finish_link_reset(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        if let Some(until) = self.link_reset {
            delay(h, until.since(h.now())).await;
            let bit = b::Clock::LINK_SW_RST;
            latch(&self.m.blk, b::LINK_CLKRST, bit.mask(), |clk| {
                clk.without(bit)
            })?;
            self.link_reset = None;
        }
        Ok(())
    }

    // linux: exynos_usbcon_dp_pullup_en.
    fn session(&self, valid: bool) -> Result<()> {
        let m = &self.m.blk;
        let v = u32::from(valid);
        change(m, b::UTMI_CTRL, |old| {
            old.with(b::Utmi::FORCE_BVALID, v)
                .with(b::Utmi::FORCE_VBUSVALID, v)
        })?;
        verify(m, b::UTMI_CTRL, 3, v * 3)
    }
    /// Override the B-session and VBUS indications to the link.
    pub fn set_pullup(&mut self, valid: bool) -> Result<()> {
        self.running()?;
        self.session(valid)
    }

    // linux: exynos_usbcon_detach_pipe3_phy.
    pub(crate) fn detach(&self) -> Result<()> {
        let m = &self.m.blk;
        latch(m, b::LINKCTRL, 0x7_0000, |v| {
            v.with(b::LinkCtrl::FORCE_PIPE_EN, 1)
                .without(b::LinkCtrl::FORCE_PHYSTATUS)
                .with(b::LinkCtrl::FORCE_RXELECIDLE, 1)
        })?;
        latch(m, b::LINK_CLKRST, b::Clock::LINK_PCLK_SEL.mask(), |v| {
            v.without(b::Clock::LINK_PCLK_SEL)
        })
    }
    // linux: exynos_usbcon_disable_pipe3_phy and exynos_usbcon_ready_to_pipe3_phy.
    fn resistance_mux(&self, pipe: bool) -> Result<()> {
        change(&self.m.blk, b::HSP_MISC, |v| {
            v.with(b::Misc::SEL_RES_TUNE_MUX, if pipe { 1 } else { 2 })
                .with(b::Misc::SET_REQ_IN2, u32::from(!pipe))
                .without(b::Misc::SET_ACK_IN2)
                .without(b::Misc::SET_REQ_IN1)
                .without(b::Misc::SET_ACK_IN1)
        })
    }
    pub(crate) fn disable_link_pipe(&self) -> Result<()> {
        self.detach()?;
        self.resistance_mux(false)
    }
    pub(crate) fn attach(&self) -> Result<()> {
        let m = &self.m.blk;
        latch(m, b::LINKCTRL, b::LinkCtrl::FORCE_PIPE_EN.mask(), |v| {
            v.without(b::LinkCtrl::FORCE_PIPE_EN)
        })?;
        self.resistance_mux(true)?;
        latch(m, b::LINK_CLKRST, b::Clock::LINK_PCLK_SEL.mask(), |v| {
            v.with(b::Clock::LINK_PCLK_SEL, 1)
        })
    }

    fn pll(&self) -> Result<()> {
        let m = &self.m.eusb;
        let p = self.cfg.reference.pll(self.cfg.revision);
        change(m, e::CMN_CTRL, |v| {
            v.with(e::Common::PHY_CFG_RPTR_MODE, 1)
                .with(e::Common::REF_FREQ_SEL, p.select)
        })?;
        let mut a = read(m, e::PLLCFG0)?.with(e::Pll0::PLL_FB_DIV, p.feedback);
        let mut b = read(m, e::PLLCFG1)?.with(e::Pll1::PLL_REF_DIV, p.reference);
        if let Some(prop) = p.proportional {
            a = a
                .with(e::Pll0::PLL_INT_CNTRL, 4)
                .with(e::Pll0::PLL_GMP_CNTRL, 2);
            b = b
                .without(e::Pll1::PLL_VREF_TUNE)
                .with(e::Pll1::PLL_PROP_CNTRL, prop);
        }
        m.write(e::PLLCFG0, a);
        m.write(e::PLLCFG1, b);
        if p.clear_bias {
            change(m, e::PLLCFG0, |v| v.without(e::Pll0::PLL_CPBIAS_CNTRL))?;
        }
        Ok(())
    }
    fn tune_eusb(&self) -> Result<()> {
        let m = &self.m.eusb;
        let mut tx = read(m, e::TXTUNE)?.without(e::Tx::FSLS_VREF_TUNE);
        let mut rx = read(m, e::RXTUNE)?;
        for tune in self.cfg.eusb {
            (tx, rx) = tune.apply(tx, rx).ok_or(Invalid::Tune)?;
        }
        m.write(e::TXTUNE, tx);
        m.write(e::RXTUNE, rx);
        Ok(())
    }
    // linux: phy-exynos-eusb.c phy_exynos_eusb_initiate.
    pub(crate) async fn init_eusb(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        let m = &self.m.eusb;
        let t = self.cfg.timeouts;
        latch(m, e::RST_CTRL, 0x33, |v| {
            v.with(e::Reset::PHY_RESET, 1)
                .with(e::Reset::PHY_RESET_OVRD_EN, 1)
                .with(e::Reset::UTMI_PORT_RESET, 1)
                .with(e::Reset::UTMI_PORT_RESET_OVRD_EN, 1)
        })?;
        self.pll()?;
        self.tune_eusb()?;
        latch(m, e::TESTSE, e::Test::TEST_IDDQ.mask(), |v| {
            v.without(e::Test::TEST_IDDQ)
        })?;
        latch(m, e::CMN_CTRL, e::Common::PHY_ENABLE.mask(), |v| {
            v.without(e::Common::PHY_ENABLE)
        })?;
        h.fence(Fence::Full);
        delay(h, t.iddq).await;
        latch(m, e::RST_CTRL, e::Reset::PHY_RESET.mask(), |v| {
            v.without(e::Reset::PHY_RESET)
        })?;
        delay(h, t.rext).await;
        latch(m, e::CMN_CTRL, e::Common::PHY_ENABLE.mask(), |v| {
            v.with(e::Common::PHY_ENABLE, 1)
        })?;
        self.eusb_ready = Some(h.now() + t.utmi + t.ese1);
        delay(h, t.utmi).await;
        delay(h, t.ese1).await;
        self.eusb_ready = None;
        change(m, e::RST_CTRL, |v| {
            v.without(e::Reset::UTMI_PORT_RESET)
                .without(e::Reset::UTMI_PORT_RESET_OVRD_EN)
        })?;
        verify(m, e::RST_CTRL, 0x33, 2)?;
        verify(m, e::CMN_CTRL, 1, 1)
    }
    /// Pulse eUSB link reset and reinitialize its PLL and calibration.
    /// Quiesce UTMI and keep the external repeater active beforehand.
    /// linux: `phy_exynos_eusb_reset` and `phy_exynos_eusb_initiate`.
    pub async fn reset_eusb(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.running()?;
        enter(h, &mut self.state, State::Reset);
        let r = async {
            let m = &self.m.eusb;
            latch(m, e::RST_CTRL, 3, |v| {
                v.with(e::Reset::PHY_RESET, 1)
                    .with(e::Reset::PHY_RESET_OVRD_EN, 1)
            })?;
            latch(m, e::CMN_CTRL, e::Common::PHY_ENABLE.mask(), |v| {
                v.without(e::Common::PHY_ENABLE)
            })?;
            self.init_eusb(h).await
        }
        .await;
        self.finish(h, r)
    }
    // linux: phy_exynos_eusb_terminate.
    pub(crate) async fn terminate(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        let m = &self.m.eusb;
        let hold = self.cfg.timeouts.ese1;
        let wait = self
            .eusb_ready
            .map_or(hold, |until| until.since(h.now()).max(hold));
        delay(h, wait).await;
        self.eusb_ready = None;
        latch(m, e::CMN_CTRL, e::Common::PHY_ENABLE.mask(), |v| {
            v.without(e::Common::PHY_ENABLE)
        })?;
        latch(m, e::RST_CTRL, e::Reset::PHY_RESET.mask(), |v| {
            v.with(e::Reset::PHY_RESET, 1)
        })?;
        change(m, e::TESTSE, |v| v.with(e::Test::TEST_IDDQ, 1))?;
        verify(
            m,
            e::TESTSE,
            e::Test::TEST_IDDQ.mask(),
            e::Test::TEST_IDDQ.mask(),
        )
    }

    /// Enable or disable line-state observation.
    /// linux: `exynos_usbcon_set_fsv_out_en`.
    pub fn monitor_lines(&mut self, on: bool) -> Result<()> {
        self.running()?;
        change(&self.m.blk, b::HSP_MISC, |v| {
            v.with(b::Misc::FSVP_OUT_EN, u32::from(on))
                .with(b::Misc::FSVM_OUT_EN, u32::from(on))
        })
    }
    /// Return D+ and D− comparator states after enabling the monitor.
    pub fn lines(&self) -> Result<(bool, bool)> {
        self.running()?;
        let v = read(&self.m.blk, b::HSP_MISC)?;
        Ok((v.is_set(b::Misc::FSVPLUS), v.is_set(b::Misc::FSVMINUS)))
    }
    /// Sample the eUSB PHY state machine.
    pub fn eusb_state(&self) -> Result<u32> {
        self.running()?;
        Ok(read(
            &self.m.debug,
            debug::PHY_CR_XCVR0_DIG_CTL_EUSB_STATE_JMP_DBG_OUT,
        )?
        .get(debug::State::EUSB_STATE_JMP_DBG_OUT))
    }
    /// Snapshot the 64-bit link trace, low half first.
    pub fn logic_trace(&self) -> Result<u64> {
        self.running()?;
        let lo = read(&self.m.blk, b::LINK_DEBUG_L)?;
        let hi = read(&self.m.blk, b::LINK_DEBUG_H)?;
        Ok(u64::from(lo) | (u64::from(hi) << 32))
    }
}
