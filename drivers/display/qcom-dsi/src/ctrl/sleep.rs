//! Optional link retention over a display power collapse.
//! linux: dsi_display.c dsi_pre_clkoff_cb, dsi_post_clkon_cb.
use super::{ERR, STATUS_BITS};
use crate::{
    Controller, Error, Fault, Invalid, Phy, PhyState, PllState, Result, State,
    power::{Gates, Index, Power},
    read,
    regs::{INT_CTRL, LANE_CTRL, STATUS},
    update, verify,
};
use hw::{Barrier, Diag, DmaBuffer, Hal, Mmio, lifecycle::enter};

#[derive(Clone, Copy)]
pub(super) struct Saved {
    index: Index,
    gates: Gates,
    enabled: u32,
}
const STATE: Error = Error::Invalid(Invalid::State);

impl<M: Mmio, B: DmaBuffer, F: Barrier> Controller<M, B, F> {
    fn matching(&self, phy: &Phy<impl Mmio>, power: &Power<impl Mmio>) -> Result<()> {
        if phy.cfg.count != self.cfg.link.lanes
            || phy.cfg.pads != self.cfg.pads
            || self.sleep.is_some_and(|saved| saved.index != power.index)
        {
            return Err(Error::Invalid(Invalid::Link));
        }
        Ok(())
    }
    fn continuous(&self, on: bool) -> Result<()> {
        let bit = 1 << 28;
        let value = u32::from(on) << 28;
        update(&self.regs, LANE_CTRL, bit, value)?;
        verify(&self.regs, LANE_CTRL, bit, value)
    }

    /// After stopping frame delivery and issuing any panel sleep commands,
    /// drain the link, enter ULPS and disable automatic clock gates. Keep
    /// clocks on until success. On cancellation retry this call with the
    /// same PHY, DISP_CC_MISC window and monotonic clock.
    ///
    /// The caller may now stop branch clocks and unlock the PLL, then
    /// optionally call [Self::collapse]. For shallow retention restore
    /// clocks and PLL directly before [Self::resume].
    pub async fn suspend(
        &mut self,
        h: &impl Hal,
        phy: &mut Phy<impl Mmio>,
        power: &mut Power<impl Mmio>,
    ) -> Result<()> {
        self.matching(phy, power)?;
        if self.state == State::Running {
            if phy.state() != PhyState::Enabled
                || (!phy.cfg.external && phy.pll != PllState::Active)
            {
                return Err(STATE);
            }
            self.drain(h).await?;
            self.engines(5)?;
            if read(&self.regs, STATUS)? & 0x8000_0007 != 0
                || read(&self.regs, INT_CTRL)? & ERR != 0
            {
                return Err(Error::Invalid(Invalid::Busy));
            }
            let status = power.status()?;
            if status.reset_masked || (self.cfg.link.continuous && status.gates != Gates::NONE) {
                return Err(STATE);
            }
            self.sleep = Some(Saved {
                index: power.index,
                gates: status.gates,
                enabled: self.enabled,
            });
            enter(h, &mut self.state, State::Suspending);
        } else if self.state != State::Suspending {
            return Err(STATE);
        }
        self.mask(0, 0)?;
        if self.cfg.link.continuous {
            self.continuous(false)?;
        }
        if phy.state() != PhyState::Sleeping {
            phy.ulps(h, true).await?;
        }
        power.gates(h, Gates::NONE)?;
        enter(h, &mut self.state, State::Sleeping);
        Ok(())
    }

    /// After [Self::suspend] and PLL shutdown, power down the lane blocks
    /// while retaining their request, then mask PHY reset. The caller can
    /// now remove the display domain. The global FreezeIO assertion belongs
    /// to the platform. Retry on failure before dropping resources.
    pub fn collapse(
        &mut self,
        h: &(impl Barrier + Diag),
        phy: &mut Phy<impl Mmio>,
        power: &mut Power<impl Mmio>,
    ) -> Result<()> {
        self.matching(phy, power)?;
        if !matches!(self.state, State::Sleeping | State::Clamping)
            || phy.pll != PllState::Idle
            || power.status()?.gates != Gates::NONE
        {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Clamping);
        phy.idle_off(h)?;
        power.mask_reset(h, true)?;
        enter(h, &mut self.state, State::Clamped);
        Ok(())
    }

    /// After [Self::collapse], restore supplies, bus and low-power clocks
    /// first. Reprogram the host and PHY, reassert ULPS under the clamps,
    /// unmask PHY reset and release FreezeIO. Retry directly on cancellation.
    /// The caller restores the PLL and high-speed clocks after success.
    pub async fn restore(
        &mut self,
        h: &impl Hal,
        phy: &mut Phy<impl Mmio>,
        power: &mut Power<impl Mmio>,
    ) -> Result<()> {
        self.matching(phy, power)?;
        if !phy.clamped {
            return Err(STATE);
        }
        if self.state == State::Clamped {
            let status = power.status()?;
            if !status.reset_masked || status.gates != Gates::NONE {
                return Err(STATE);
            }
            self.start_host(false)?;
            verify(&self.regs, LANE_CTRL, 1 << 28, 0)?;
            enter(h, &mut self.state, State::Restoring);
        } else if self.state != State::Restoring {
            return Err(STATE);
        }
        phy.idle_on(h).await?;
        power.mask_reset(h, false)?;
        phy.release(h)?;
        enter(h, &mut self.state, State::Sleeping);
        Ok(())
    }

    /// With the high-speed branch clocks and PLL running, resync the FIFO,
    /// leave ULPS and restore continuous clock and IRQ settings. The link
    /// then accepts panel commands. Resume the same operation on cancellation.
    pub async fn resume(
        &mut self,
        h: &impl Hal,
        phy: &mut Phy<impl Mmio>,
        power: &mut Power<impl Mmio>,
    ) -> Result<()> {
        self.matching(phy, power)?;
        let saved = self.sleep.ok_or(STATE)?;
        if phy.clamped || (!phy.cfg.external && phy.pll != PllState::Active) {
            return Err(STATE);
        }
        if self.state == State::Sleeping {
            if phy.state() != PhyState::Sleeping || power.status()?.reset_masked {
                return Err(STATE);
            }
            phy.resync()?;
            enter(h, &mut self.state, State::Waking);
        } else if self.state != State::Waking {
            return Err(STATE);
        }
        if phy.state() != PhyState::Enabled {
            phy.ulps(h, false).await?;
        }
        if self.cfg.link.continuous {
            self.continuous(true)?;
        }
        power.gates(h, saved.gates)?;
        self.engines(5)?;
        let status = read(&self.regs, INT_CTRL)?;
        if status & ERR != 0 {
            return Err(Error::Device(Fault::Interrupts(status)));
        }
        self.mask(saved.enabled, STATUS_BITS)?;
        self.sleep = None;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    /// Abandon retention with supplies and register clocks restored.
    /// Complete outstanding holds and release the clamps before resetting
    /// the host. Keep the PLL off during clamped recovery. Retry directly
    /// after cancellation. Unlock the PLL and disable the PHY afterwards.
    pub async fn abort_sleep(
        &mut self,
        h: &impl Hal,
        phy: &mut Phy<impl Mmio>,
        power: &mut Power<impl Mmio>,
    ) -> Result<()> {
        if self.sleep.is_none() {
            return if self.state == State::Reset {
                self.stop(h).await
            } else {
                Err(STATE)
            };
        }
        self.matching(phy, power)?;
        if self.state == State::Clamping {
            self.collapse(h, phy, power)?;
        }
        if phy.clamped {
            self.restore(h, phy, power).await?;
        }
        phy.settle_ulps(h).await?;
        power.gates(h, Gates::NONE)?;
        power.mask_reset(h, false)?;
        self.sleep = None;
        self.stop(h).await
    }
}
