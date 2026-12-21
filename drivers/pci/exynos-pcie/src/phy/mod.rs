//! Exynos single and dual-lane PMA, PCS and receiver eye monitor.
//! linux: `pcie-exynos-zuma-rc-cal.c` exynos_pcie_rc_phy_all_pwrdn,
//! exynos_pcie_rc_phy_all_pwrdn_clear, exynos_pcie_rc_pcie_phy_config
//! and exynos_pcie_rc_eom.
mod auxiliary;
mod calibration;
pub use auxiliary::{Auxiliary, AuxiliaryState, Pmu};

use crate::{
    Controller, Error, Invalid, Port, Profile, Result, State, Wait,
    regs::{elbi as e, ia, pcs, pma as p, soc, udbg as u},
    setup::{modify, read},
};
use hw::{
    Diag, Field, Mmio, Sleep,
    lifecycle::enter,
    wait::{self, delay},
};

/// PMA lane register stride.
pub const STRIDE: usize = 0x1000;
/// Number of receiver phase codes.
pub const PHASES: u8 = 128;
/// Number of reference voltage levels per phase.
pub const LEVELS: usize = 256;

fn lane_power(m: &impl Mmio, lane: usize, off: bool) {
    for (reg, val) in [
        (p::TX_POWER0, 0x2a),
        (p::TX_POWER1, 0xaa),
        (p::TX_POWER2, 0xa8),
        (p::RX_ENABLE, 0x80),
        (p::RX_POWER, 0x0a),
    ] {
        m.write(reg.at(lane, STRIDE), if off { val } else { 0 });
    }
}
async fn lanes_off(h: &(impl Sleep + ?Sized), m: &impl Mmio, port: Port, t: &crate::Timeouts) {
    for lane in 0..usize::from(port.lanes()) {
        lane_power(m, lane, true);
        delay(h, t.lane).await;
    }
    for lane in 0..usize::from(port.lanes()) {
        m.write(p::LANE_POWER.at(lane, 32), 0xff);
    }
    delay(h, t.lane).await;
    m.write(p::ANALOG_POWER, 0xa);
    m.write(p::POWER_TIMER, 0xaa);
    m.write(p::PHY_POWER, 0xa);
}

impl<M: Mmio> Controller<'_, M> {
    pub(crate) async fn clear_power_down(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        let t = &self.cfg.timeouts;
        let (reference, reset) = (t.reference, t.reset);
        let port = self.cfg.port;
        modify(&self.w.udbg, u::CONTROL, |x| match port {
            Port::Single => x.with(u::Clock::ENABLE, 1),
            Port::Dual => x.without(u::Clock::RESET),
        })?;
        self.settle(h, reference).await;
        let m = &self.w.pma;
        if port == Port::Dual {
            modify(m, p::OVERRIDE, |x| x & !0x30)?;
        }
        m.write(p::PHY_POWER, 0);
        m.write(p::POWER_TIMER, 0x55);
        m.write(p::ANALOG_POWER, 2);
        for lane in 0..usize::from(port.lanes()) {
            m.write(p::LANE_POWER.at(lane, 32), 0);
        }
        for lane in 0..usize::from(port.lanes()) {
            lane_power(m, lane, false);
        }
        self.settle(h, reset).await;
        Ok(())
    }
    pub(crate) async fn power_down(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let t = &self.cfg.timeouts;
        let m = &self.w.pma;
        let port = self.cfg.port;
        modify(m, p::REFCLK, |x| x & !0xc)?;
        if port == Port::Dual {
            self.w.pcs.write(pcs::POWER, 0x3_00d9);
            delay(h, t.pcs).await;
            read(&self.w.pcs, pcs::POWER)?;
        }
        lanes_off(h, m, port, t).await;
        if port == Port::Dual {
            modify(m, p::OVERRIDE, |x| (x & !0x30) | 0x20)?;
            self.w.pcs.write(pcs::POWER, 0x3_00de);
            delay(h, t.pcs).await;
            read(&self.w.pcs, pcs::POWER)?;
            wait::bit(
                h,
                Wait::PowerDown,
                m,
                p::PLL,
                p::Power::ON,
                false,
                t.power_down,
            )
            .await?;
        } else {
            delay(h, t.bias).await;
        }
        Ok(())
    }
    pub(crate) fn disable_assist(&self) {
        if self.cfg.program.is_some()
            && let Some(m) = &self.w.ia
        {
            m.write(ia::RESET, 0);
            m.write(ia::CONTROL, 0);
            self.w.elbi.write(e::IA, 0);
        }
    }
    // linux: pcie-exynos-rc.c exynos_pcie_rc_use_ia. Each pair of
    // words is supplied by a trusted caller, together with bus addresses.
    fn assist(&self) -> Result<()> {
        if let (Some(image), Some(m)) = (self.cfg.program, &self.w.ia) {
            self.w.elbi.write(e::IA, 1 << 10);
            m.write(ia::ELBI, image.elbi);
            m.write(ia::PMA, image.pma);
            m.write(ia::LOCAL, image.local);
            m.write(ia::TIMER, image.timer);
            for (i, &word) in image.words.iter().enumerate() {
                m.write(ia::PROGRAM.at(i, 4), word);
            }
            m.write(ia::CONTROL, 1);
            crate::setup::verify(m, ia::CONTROL, 1, 1)?;
        }
        Ok(())
    }
    async fn reference(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let m = &self.w.udbg;
        self.disable_assist();
        if let Some(value) = self.cfg.de_emphasis {
            let x = (read(&self.w.pcs, pcs::EMPHASIS)? & !(0x1f << 12)) | (u32::from(value) << 12);
            for i in 0..9 {
                self.w.pcs.write(pcs::EMPHASIS.at(i, 4), x);
            }
        }
        self.w.pma.write(p::INPUT, 3);
        match self.cfg.port {
            Port::Single => modify(m, u::CONTROL, |x| x.with(u::Clock::ENABLE, 1))?,
            Port::Dual => modify(m, u::INIT, |x| x.without(u::Initial::RESET))?,
        }
        modify(m, u::CONTROL, |x| x.without(u::Clock::RESET))?;
        self.settle(h, self.cfg.timeouts.reset).await;
        let m = &self.w.udbg;
        let t = &self.cfg.timeouts;
        match self.cfg.port {
            Port::Single => {
                wait::bit(
                    h,
                    Wait::Reference,
                    m,
                    u::SINGLE_STATUS,
                    u::Single::LOCK,
                    true,
                    t.lock,
                )
                .await?;
            }
            Port::Dual => {
                wait::bit(
                    h,
                    Wait::Reference,
                    m,
                    u::DUAL_STATUS,
                    u::Dual::LOCK,
                    true,
                    t.lock,
                )
                .await?;
            }
        }
        modify(&self.w.soc, soc::REFCLK, |x| {
            x.without(soc::Reference::TCXO)
        })?;
        modify(&self.w.soc, soc::REFCLK, |x| {
            x.with(soc::Reference::SOURCE, 3)
        })?;
        Ok(())
    }
    async fn reset_phy(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        self.w.elbi.write(e::DEVICE_TYPE, 4);
        self.calibration_reset(h).await?;
        let m = &self.w.elbi;
        for release in [1, 0] {
            m.write(e::PMA_RESET, release);
            m.write(e::PCS_RESET, release);
            m.write(e::PHY_RESET, release);
        }
        m.write(e::SLAVE_NAK, 1);
        Ok(())
    }
    fn tune(&self) -> Result<()> {
        let m = &self.w.pma;
        let port = self.cfg.port;
        for &(reg, value) in calibration::INITIAL {
            m.write(reg, value);
        }
        if port == Port::Dual {
            let (reg, value) = calibration::DUAL_PRESET;
            m.write(reg, value);
        }
        for &(reg, value) in calibration::COMMON {
            m.write(reg, value);
        }
        for lane in 0..usize::from(port.lanes()) {
            for &(reg, value) in calibration::LANE {
                m.write(reg.at(lane, STRIDE), value);
            }
        }
        let profile = if port == Port::Single {
            self.cfg.profile
        } else {
            Profile::Generic
        };
        match profile {
            Profile::Broadcom => {
                m.write(p::DCC, 2);
                m.write(p::RX_EXIT, 0x23);
                m.write(p::PLL_EXIT, 0x3c);
            }
            Profile::Qualcomm => {
                m.write(p::POST, 1);
                m.write(p::PRE, 8);
                m.write(p::AC, 2);
            }
            _ => {}
        }
        if port == Port::Single {
            modify(m, p::RX_ADJUST, |x| x | 1)?;
        }
        let pcs = &self.w.pcs;
        pcs.write(pcs::TIMING, 0x100b_0604);
        pcs_timing(
            pcs,
            7,
            if profile == Profile::Broadcom {
                0x700
            } else {
                0x10
            },
        );
        if profile == Profile::Samsung {
            pcs.write(pcs::XO, 0x3d);
            for reg in [p::COMMON_40, p::COMMON_2D4, p::COMMON_358, p::REFCLK] {
                m.write(reg, 2);
            }
            pcs_timing(pcs, 5, 0x10);
        }
        if profile == Profile::Broadcom {
            pcs.write(pcs::L1_EXIT, 0x0160_0202);
        }
        Ok(())
    }
    pub(crate) async fn calibrate(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.reference(h).await?;
        self.reset_phy(h).await?;
        self.tune()?;
        let reset = self.cfg.timeouts.reset;
        self.w.elbi.write(e::PMA_RESET, 1);
        self.settle(h, reset).await;
        self.w.elbi.write(e::PCS_RESET, 1);
        self.w.elbi.write(e::PHY_RESET, 1);
        // The calibration loop leaves the PMA pointer on the last lane.
        let last = usize::from(self.cfg.port.lanes() - 1);
        self.settle(h, reset).await;
        let t = &self.cfg.timeouts;
        let m = &self.w.pma;
        wait::bit(
            h,
            Wait::Pll,
            m,
            p::LOCK.at(last, STRIDE),
            p::Clock::LOCK,
            true,
            t.lock,
        )
        .await?;
        delay(h, t.reset).await;
        wait::bit(
            h,
            Wait::Cdr,
            m,
            p::CDR.at(last, STRIDE),
            Field::new(4, 1),
            true,
            t.lock,
        )
        .await?;
        delay(h, t.reset).await;
        wait::bit(
            h,
            Wait::Offset,
            m,
            p::DONE.at(last, STRIDE),
            Field::new(7, 1),
            true,
            t.lock,
        )
        .await?;
        if self.cfg.port == Port::Dual {
            modify(&self.w.udbg, u::INIT, |x| x.with(u::Initial::OVERRIDE, 3))?;
        }
        m.write(p::INPUT, 0);
        self.w.elbi.write(e::DBI_L1_EXIT_DISABLE, 1);
        self.assist()
    }

    /// Sample a contiguous row of the receiver eye into the caller's
    /// slice. Each element receives the 14-bit error count at one voltage.
    /// Keep the link in L0 with other traffic stopped. Earlier measurements
    /// remain available on timeout. After cancellation call [`Self::stop`].
    pub async fn eye(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        lane: u8,
        phase: u8,
        first: u8,
        samples: &mut [u16],
    ) -> Result<()> {
        self.running()?;
        if lane >= self.cfg.port.lanes()
            || phase >= PHASES
            || samples.is_empty()
            || samples.len() > LEVELS - usize::from(first)
        {
            return Err(Invalid::Eye.into());
        }
        enter(h, &mut self.state, State::Measuring);
        let m = self.w.pma.window(usize::from(lane) * STRIDE);
        stop_eye(&m);
        for (reg, value) in [
            (p::SETTLE, 2),
            (p::SAMPLES, 0xa),
            (p::COEFFICIENT, 3),
            (p::HOLD, 0x27),
            (p::SETTLE, 0xe2),
            (p::BIT_WIDTH, 0x50),
            (p::MODE, 0x14),
            (p::RX_ENABLE, 2),
        ] {
            m.write(reg, value);
        }
        m.write(p::PHASE, u32::from(phase));
        let result = eye_row(h, &m, first, samples, self.cfg.timeouts.eye).await;
        if matches!(result, Err(Error::Gone)) {
            enter(h, &mut self.state, State::Failed);
        } else {
            stop_eye(&m);
            enter(h, &mut self.state, State::Running);
        }
        result
    }
}

fn pcs_timing(m: &impl Mmio, timer1: u32, timer3: u32) {
    m.write(pcs::CLKREQ, 0x0007_00d5);
    m.write(pcs::P1, 0x1640_0000);
    m.write(pcs::P1_STEP, 0x0860_0000);
    m.write(pcs::P1_IDLE, 0x1850_0000);
    m.write(pcs::P12, 0x6070_0000);
    m.write(pcs::TIMER1, timer1);
    m.write(pcs::TIMER2, 0x100);
    m.write(pcs::TIMER3, timer3);
}
fn stop_eye(m: &impl Mmio) {
    m.write(p::HOLD, 0x21);
    m.write(p::MODE, 0);
    m.write(p::RX_ENABLE, 0);
}
async fn eye_row(
    h: &(impl Sleep + Diag + ?Sized),
    m: &impl Mmio,
    first: u8,
    samples: &mut [u16],
    bound: wait::Bound,
) -> Result<()> {
    for (i, result) in samples.iter_mut().enumerate() {
        m.write(p::MODE, 0x14);
        m.write(p::RX_ENABLE, 2);
        m.write(p::VREF, u32::from(first) + i as u32);
        m.write(p::RX_ENABLE, 3);
        wait::bit(h, Wait::Eye, m, p::DONE, Field::new(0, 1), true, bound).await?;
        *result = (((read(m, p::ERROR_HIGH)? & 63) << 8) | (read(m, p::ERROR_LOW)? & 255)) as u16;
    }
    Ok(())
}
