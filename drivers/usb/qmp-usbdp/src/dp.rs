//! QMP v3 DP AUX calibration, link PLL and per-training-step drive levels.
//! The DP link controller owns AUX transactions and the DPCD loop.

use crate::{
    Controller, Drive, Error, Invalid, Level, Link, Rate, Resource, Result, State, Wait,
    ctrl::vote, regs as r, tuning,
};
use hw::{Diag, Fence, Hal, Mmio, Sleep, lifecycle::enter, wait};

impl<M: Mmio> Controller<'_, M> {
    /// linux: `qmp_v3_dp_aux_init`. Clamp, start the bias network,
    /// cycle PSR power down and enable both lane banks for AUX.
    pub(crate) fn init_aux(&mut self) -> Result<()> {
        let m = &self.mmio;
        m.write(r::DP_PHY_PD_CTL, 0x65);
        m.write(r::DP_COM_BIAS_EN_CLKBUFLR_EN, 0x1b);
        m.write(r::DP_PHY_PD_CTL, 2);
        m.write(r::DP_PHY_PD_CTL, 0x7d);
        m.write(r::DP_COM_BIAS_EN_CLKBUFLR_EN, 0x3f);
        for (i, value) in [0, 0x13, 0x24, 0, 0x0a, 0x26, 0x0a, 3, 0xbb, 3]
            .into_iter()
            .enumerate()
        {
            m.write(r::DP_PHY_AUX_CFG0.at(i, 4), value);
        }
        self.aux = 0;
        m.write(r::DP_PHY_AUX_INTERRUPT_MASK, 0x1f);
        self.check(r::DP_PHY_AUX_INTERRUPT_MASK, 0x1f, 0x1f)
    }

    /// Retry the next AUX receiver trim. Called once per external retry.
    /// linux: `qmp_v3_calibrate_dp_phy`.
    pub fn calibrate_aux(&mut self) -> Result<u8> {
        if self.state != State::Running || self.route.is_none_or(|r| r.mode.dp_lanes() == 0) {
            return Err(Invalid::State.into());
        }
        let values = [0x13u8, 0x23, 0x1d];
        let next = (self.aux + 1) % values.len();
        let reg = r::DP_PHY_AUX_CFG0.at(1, 4);
        self.mmio.write(reg, u32::from(values[next]));
        self.check(reg, 0xff, u32::from(values[next]))?;
        self.aux = next;
        Ok(values[next])
    }

    /// Current DP transmitter status.
    pub const fn link(&self) -> Option<Link> {
        self.dp_link
    }

    /// Apply training feedback to both transmitters without cycling
    /// clocks. The lane count must match the running link.
    #[inline]
    pub fn train(&mut self, levels: &[Level]) -> Result<Drive> {
        let link = self.dp_link.ok_or(Invalid::State)?;
        if !matches!(self.state, State::Running | State::Suspended(_)) {
            return Err(Invalid::State.into());
        }
        if levels.len() != usize::from(link.lanes) {
            return Err(Invalid::Lanes(levels.len()).into());
        }
        let drive = Drive::for_lanes(link.rate, levels).ok_or(Invalid::Drive)?;
        self.set_drive(drive, link.lanes);
        Ok(drive)
    }

    // linux: qmp_v3_configure_dp_tx, qmp_combo_configure_dp_swing.
    #[inline]
    fn set_drive(&self, drive: Drive, lanes: u8) {
        let m = &self.mmio;
        for lane in 0..2 {
            m.write(
                r::DP_TX_TX_DRV_LVL.at(lane, r::LANE_STRIDE),
                u32::from(drive.voltage),
            );
            m.write(
                r::DP_TX_TX_EMP_POST1_LVL.at(lane, r::LANE_STRIDE),
                u32::from(drive.emphasis),
            );
        }
        let (bias, highz) = if lanes == 1 {
            (0x3e, 0x13)
        } else {
            (0x3f, 0x10)
        };
        for lane in 0..2 {
            m.write(r::DP_TX_HIGHZ_DRVR_EN.at(lane, r::LANE_STRIDE), highz);
            m.write(r::DP_TX_TRANSCEIVER_BIAS_EN.at(lane, r::LANE_STRIDE), bias);
        }
    }

    // linux: qmp_combo_dp_serdes_init, qmp_combo_dp_power_on.
    fn program_dp(&self, link: Link, drive: Drive) {
        use tuning::{
            DP_SERDES, DP_SERDES_HBR, DP_SERDES_HBR2, DP_SERDES_HBR3, DP_SERDES_RBR, DP_TX, apply,
        };
        let rate = match link.rate {
            Rate::Rbr => DP_SERDES_RBR,
            Rate::Hbr => DP_SERDES_HBR,
            Rate::Hbr2 => DP_SERDES_HBR2,
            Rate::Hbr3 => DP_SERDES_HBR3,
        };
        apply(&self.mmio, DP_SERDES, 0);
        apply(&self.mmio, rate, 0);
        for lane in 0..2 {
            apply(&self.mmio, DP_TX, lane);
        }
        self.set_drive(drive, link.lanes);
    }

    async fn wait_dp(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        wait::bit(
            h,
            Wait::DpReady,
            &self.mmio,
            r::DP_PHY_STATUS,
            r::DpStatus::READY,
            true,
            self.cfg.timeouts.dp_ready,
        )
        .await?;
        Ok(())
    }

    /// Program link rate, lane allocation and initial drive. Wait for both
    /// readiness indications and verify reacquisition after the CFG pulse.
    /// AUX is available before this call. Stop the link before changing
    /// rate or lane count. linux: `qmp_v3_configure_dp_phy`.
    pub async fn start_dp(
        &mut self,
        h: &(impl Hal + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        rate: Rate,
        levels: &[Level],
    ) -> Result<Link> {
        let route = self.route.ok_or(Invalid::State)?;
        if self.state != State::Running || self.dp_clocks.is_some() || route.mode.dp_lanes() == 0 {
            return Err(Invalid::State.into());
        }
        if !matches!(levels.len(), 1 | 2 | 4) || levels.len() > route.mode.dp_lanes() {
            return Err(Invalid::Lanes(levels.len()).into());
        }
        let drive = Drive::for_lanes(rate, levels).ok_or(Invalid::Drive)?;
        let link = Link {
            rate,
            lanes: levels.len() as u8,
        };
        enter(h, &mut self.state, State::Configured);
        let result = async {
            let m = &self.mmio;
            self.program_dp(link, drive);
            let (pd, mode) = link.mux(route.orientation);
            m.write(r::DP_PHY_PD_CTL, pd);
            m.write(r::DP_PHY_MODE, mode);
            m.write(r::DP_PHY_TX0_TX1_LANE_CTL, 5);
            m.write(r::DP_PHY_TX2_TX3_LANE_CTL, 5);
            let clocks = rate.clocks();
            m.write(r::DP_PHY_VCO_DIV, u32::from(clocks.div));
            h.fence(Fence::Full);
            self.dp_clocks = Some(clocks);
            vote(&mut self.votes, set, Resource::DpClocks(clocks), true).await?;
            m.write(r::DP_PHY_AUX_CFG0.at(2, 4), 4);
            for cfg in [1, 5, 1, 9] {
                m.write(r::DP_PHY_CFG, cfg);
            }
            m.write(r::DP_COM_RESETSM_CNTRL, 0x20);
            wait::bit(
                h,
                Wait::DpPll,
                m,
                r::DP_COM_C_READY_STATUS,
                r::CommonStatus::READY,
                true,
                self.cfg.timeouts.dp_pll,
            )
            .await?;
            m.write(r::DP_PHY_CFG, 0x19);
            self.wait_dp(h).await?;
            m.write(r::DP_PHY_CFG, 0x18);
            wait::delay(h, self.cfg.timeouts.dp_retrigger).await;
            m.write(r::DP_PHY_CFG, 0x19);
            self.wait_dp(h).await?;
            Ok(link)
        }
        .await;
        if result.is_ok() {
            self.dp_link = Some(link);
        } else {
            // linux: qmp_combo_dp_power_off. Return the failed poll,
            // preserve the USB port when only the DP PLL failed.
            let release = self.disable_dp(set).await;
            if result == Err(Error::Gone) || release.is_err() {
                enter(h, &mut self.state, State::Failed);
            } else if let Err(error) = self.init_aux() {
                enter(h, &mut self.state, State::Failed);
                return Err(error);
            }
            hw::ignore(h, Wait::Release, release);
        }
        if self.state == State::Configured {
            enter(h, &mut self.state, State::Running);
        }
        result
    }

    // linux: qmp_combo_dp_power_off.
    pub(crate) async fn disable_dp(
        &mut self,
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        if self.route.is_some_and(|r| r.mode.dp_lanes() != 0) {
            self.mmio.write(r::DP_PHY_PD_CTL, 2);
            self.dp_link = None;
        }
        if let Some(clocks) = self.dp_clocks {
            vote(&mut self.votes, set, Resource::DpClocks(clocks), false).await?;
            self.dp_clocks = None;
        }
        Ok(())
    }

    /// Release the DP transmitter and restore AUX without changing the
    /// USB link. A suspended USB consumer must resume before this call.
    pub async fn stop_dp(
        &mut self,
        h: &(impl Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        if self.state != State::Running || self.dp_link.is_none() {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configured);
        let result = async {
            self.disable_dp(set).await?;
            self.init_aux()
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_err() {
                State::Failed
            } else {
                State::Running
            },
        );
        result
    }
}
