//! Lane requests of the v7.2 PHY and what is left of them over a power
//! collapse. linux: dsi_phy_hw_v7_2.c, dsi_phy_idle_ctrl.
use super::{
    Phy, STATE,
    regs::{
        CTRL_3, CTRL_4, GLBL_DIGTOP_SPARE10, LANE_CTRL1, LANE_CTRL2, LANE_CTRL3, LANE_STATUS0,
        PLL_CNTRL,
    },
};
use crate::{Error, Fault, PhyState, PllState, Result, phy::Retain, posted, read, verify};
use dsi::link::Lanes;
use hw::{Barrier, Diag, Fence, Mmio, Sleep, lifecycle::enter};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Progress {
    Idle,
    Entry,
    WaitingEntry,
    Wake,
    Stop,
}

impl<M: Mmio> Phy<M> {
    /// Enter or leave ultra-low power with the clock and all active data
    /// lanes. Repeat the same direction after cancellation, the elapsed part
    /// of each wait counts. Before a shutdown after an error call
    /// [`Self::settle_ulps`].
    pub async fn ulps<H: Sleep + Diag + ?Sized>(&mut self, h: &H, entering: bool) -> Result<()> {
        if self.clamped || !self.pll.stable() {
            return Err(STATE);
        }
        if self.progress == Progress::Idle {
            if entering {
                if self.state != PhyState::Enabled {
                    return Err(STATE);
                }
                self.wait_lanes(h, false).await?;
            } else {
                if self.state != PhyState::Sleeping {
                    return Err(STATE);
                }
                verify(&self.regs, LANE_STATUS0, self.mask, 0)?;
            }
            self.signal(h, entering)?;
        } else if entering != matches!(self.progress, Progress::Entry | Progress::WaitingEntry) {
            return Err(STATE);
        }
        self.finish(h).await
    }
    fn signal(&mut self, h: &(impl Sleep + Diag + ?Sized), entering: bool) -> Result<()> {
        enter(h, &mut self.state, PhyState::Starting);
        let t = self.cfg.timeouts.common;
        let (r, duration, next) = if entering {
            (LANE_CTRL1, t.settle, Progress::Entry)
        } else {
            self.receiver(true)?;
            (LANE_CTRL2, t.wake, Progress::Wake)
        };
        // Also an edge without an answer may have reached the lanes.
        let result = posted(&self.regs, r, 31, self.mask);
        self.delay.arm(h.now(), duration);
        if let Err(e) = result {
            enter(h, &mut self.state, PhyState::Failed);
            return Err(e);
        }
        self.progress = next;
        Ok(())
    }
    fn clear_exit(&self) -> Result<()> {
        let m = &self.regs;
        posted(m, LANE_CTRL1, 31, 0)?;
        posted(m, LANE_CTRL2, 31, 0)?;
        posted(m, LANE_CTRL3, 31, self.mask)?;
        posted(m, LANE_CTRL3, 31, 0)
    }
    async fn finish(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.delay.finish(h).await;
        if self.progress == Progress::Wake {
            let result = self.clear_exit();
            self.delay.arm(h.now(), self.cfg.timeouts.common.settle);
            if let Err(e) = result {
                self.progress = Progress::Idle;
                enter(h, &mut self.state, PhyState::Failed);
                return Err(e);
            }
            self.progress = Progress::Stop;
            self.delay.finish(h).await;
        }
        if self.progress == Progress::Entry {
            self.receiver(false)?;
            self.progress = Progress::WaitingEntry;
        }
        let (success, result) = match self.progress {
            Progress::WaitingEntry => (PhyState::Sleeping, self.wait_lanes(h, true).await),
            Progress::Stop => {
                let result = self
                    .wait_lanes(h, false)
                    .await
                    .and_then(|()| verify(&self.regs, LANE_STATUS0, self.mask, self.mask));
                (PhyState::Enabled, result)
            }
            Progress::Idle => return Ok(()),
            Progress::Wake | Progress::Entry => return Err(STATE),
        };
        self.progress = Progress::Idle;
        let next = if result.is_ok() {
            success
        } else {
            PhyState::Failed
        };
        enter(h, &mut self.state, next);
        result
    }
    /// Finish interrupted lane signaling before a PLL or lane shutdown, and
    /// the 2 µs in which the reference generator loses its vote after
    /// [`crate::Controller::collapse`]. Only then may the supply go.
    pub async fn settle_ulps(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.clamped {
            self.delay.finish(h).await;
            return Ok(());
        }
        self.finish(h).await
    }
    pub(super) fn pending_ulps(&self) -> bool {
        self.progress != Progress::Idle || self.delay.pending()
    }
}

impl<M: Mmio> Retain for Phy<M> {
    fn wiring(&self) -> (u8, Lanes) {
        (self.cfg.count, self.cfg.pads)
    }
    fn state(&self) -> PhyState {
        self.state
    }
    fn clocked(&self) -> bool {
        self.pll == PllState::Active
    }
    fn unclocked(&self) -> bool {
        self.pll == PllState::Idle
    }
    fn clamped(&self) -> bool {
        self.clamped
    }
    fn resync(&mut self) -> Result<()> {
        Phy::resync(self)
    }
    async fn ulps<H: Sleep + Diag + ?Sized>(&mut self, h: &H, entering: bool) -> Result<()> {
        Phy::ulps(self, h, entering).await
    }
    async fn settle<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.clamped {
            return Err(STATE);
        }
        self.finish(h).await
    }
    // linux: dsi_phy_hw_v7_2_phy_idle_off. CTRL_4 clamps the pads.
    fn idle_off<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == PhyState::Clamped {
            return Ok(());
        }
        if self.state != PhyState::Sleeping {
            return Err(STATE);
        }
        let m = &self.regs;
        if self.pll != PllState::Idle || read(m, PLL_CNTRL)? & 1 != 0 {
            return Err(Error::Device(Fault::Pll));
        }
        posted(m, CTRL_4, 5, 1)?;
        posted(m, CTRL_3, 4, 0)?;
        self.receiver(false)?;
        let result = posted(m, GLBL_DIGTOP_SPARE10, 1, 0);
        self.delay.arm(h.now(), self.cfg.timeouts.unvote);
        result?;
        self.clamped = true;
        enter(h, &mut self.state, PhyState::Clamped);
        Ok(())
    }
    // linux: dsi_phy_idle_ctrl. There is no operation of its own for it, the
    // PHY is enabled as from cold.
    async fn idle_on<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !self.clamped || self.pll != PllState::Idle {
            return Err(STATE);
        }
        if self.state == PhyState::Sleeping {
            return Ok(());
        }
        if self.progress == Progress::Idle {
            self.delay.finish(h).await;
            self.power_up(h).await?;
            self.signal(h, true)?;
        }
        self.finish(h).await
    }
    // The settings already gave CTRL_4 its open value, and linux has no
    // clamp_ctrl for this version.
    fn release<H: Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !self.clamped || self.state != PhyState::Sleeping {
            return Err(STATE);
        }
        verify(&self.regs, CTRL_4, 5, 4)?;
        h.fence(Fence::Full);
        self.clamped = false;
        Ok(())
    }
}
