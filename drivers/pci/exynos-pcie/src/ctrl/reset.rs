//! Persistent timing of the active-low POWER reset.
//! linux: pcie-exynos-zuma-rc-cal.c exynos_pcie_rc_pcie_phy_config
//! and pcie-exynos-rc.c exynos_pcie_rc_poweroff.
//!
//! During a cancelled reset, only the reset register is accessible.
//! Once shutdown reaches the clock gate, leave the PMA alone until a
//! fresh start. Keep the deadline on the port across dropped futures.

use super::Controller;
use crate::{
    Port, Result,
    regs::{elbi as e, udbg as u},
    setup::{modify, verify},
};
use core::time::Duration;
use hw::{Diag, Instant, Mmio, Sleep, wait::delay};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Reset {
    Idle,
    Calibrating(Instant),
    Settling(Instant),
    Shutdown(Instant),
    PhyDown,
    Gating,
    Gated(Instant),
}

impl<M: Mmio> Controller<'_, M> {
    pub(crate) fn can_read_history(&self) -> bool {
        self.powered && self.reset == Reset::Idle
    }
    pub(crate) async fn settle(&mut self, h: &(impl Sleep + ?Sized), hold: Duration) {
        self.reset = Reset::Settling(h.now() + hold);
        delay(h, hold).await;
        self.reset = Reset::Idle;
    }
    pub(crate) async fn calibration_reset(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        let m = &self.w.elbi;
        m.write(e::SOFT_RESET, e::Reset(0xf));
        verify(m, e::SOFT_RESET, 0xf, 0xf)?;
        m.write(e::SOFT_RESET, e::Reset(0xd));
        verify(m, e::SOFT_RESET, 0, e::Reset::POWER.mask())?;
        self.reset = Reset::Calibrating(h.now() + self.cfg.timeouts.reset);
        self.finish_reset(h).await
    }
    pub(super) fn shutdown_reset(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        let m = &self.w.elbi;
        modify(m, e::SOFT_RESET, |x| x.without(e::Reset::POWER))?;
        verify(m, e::SOFT_RESET, 0, e::Reset::POWER.mask())?;
        self.reset = Reset::Shutdown(h.now() + self.cfg.timeouts.power_reset);
        Ok(())
    }
    // Finish an interrupted calibration or shutdown pulse before making
    // any unrelated register access. Failed releases retain ownership.
    pub(super) async fn finish_reset(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        if let Reset::Calibrating(until) | Reset::Shutdown(until) = self.reset {
            delay(h, until.since(h.now())).await;
            let m = &self.w.elbi;
            let power = e::Reset::POWER;
            modify(m, e::SOFT_RESET, |x| x.with(power, 1))?;
            verify(m, e::SOFT_RESET, power.mask(), power.mask())?;
            self.reset = if matches!(self.reset, Reset::Calibrating(_)) {
                Reset::Settling(h.now() + self.cfg.timeouts.reset)
            } else {
                Reset::PhyDown
            };
        }
        if let Reset::Settling(until) = self.reset {
            delay(h, until.since(h.now())).await;
            self.reset = Reset::Idle;
        }
        Ok(())
    }
    pub(super) async fn finish_shutdown(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.reset == Reset::PhyDown {
            self.power_down(h).await?;
            self.reset = Reset::Gating;
        }
        if self.reset == Reset::Gating {
            let m = &self.w.udbg;
            let (field, value) = match self.cfg.port {
                Port::Single => (u::Clock::ENABLE, 0),
                Port::Dual => (u::Clock::RESET, 1),
            };
            modify(m, u::CONTROL, |x| x.with(field, value))?;
            verify(
                m,
                u::CONTROL,
                u::Clock(0).with(field, value).0,
                field.mask(),
            )?;
            self.reset = Reset::Gated(h.now() + self.cfg.timeouts.reset);
        }
        if let Reset::Gated(until) = self.reset {
            delay(h, until.since(h.now())).await;
            self.powered = false;
            self.reset = Reset::Idle;
        }
        Ok(())
    }
}
