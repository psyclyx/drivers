//! D-PHY v3 lane requests, retained intervals and FreezeIO.
//! linux: dsi_phy_enable_ulps, dsi_phy_disable_ulps and dsi_phy_hw_v3_0.c.
use super::{Phy, PhyState, Retain};
use crate::{
    Error, Invalid, PllState, Result, posted, read,
    regs::{LANE_CTRL1, LANE_CTRL2, LANE_CTRL3, LANE_STATUS0, LN_DCTRL, VREG_CTRL},
    verify,
};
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
const STATE: Error = Error::Invalid(Invalid::State);

impl<M: Mmio> Phy<M> {
    /// Enter or leave ultra-low power with the clock and all active data pads.
    /// Repeat the same operation after cancellation. The elapsed portion of
    /// each minimum wait counts. Keep clocks and the monotonic timebase live.
    /// Before shutting down after an error call [Self::settle_ulps].
    pub async fn ulps<H: Sleep + Diag + ?Sized>(&mut self, h: &H, entering: bool) -> Result<()> {
        if self.clamped || !self.pll.stable() {
            return Err(STATE);
        }
        if self.progress == Progress::Idle {
            if entering {
                if self.state != PhyState::Enabled {
                    return Err(STATE);
                }
                self.lanes(h, false).await?;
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
        let (r, duration, next) = if entering {
            (LANE_CTRL1, self.cfg.timeouts.settle, Progress::Entry)
        } else {
            posted(&self.regs, VREG_CTRL, 0xff, 0x59)?;
            self.receiver(true)?;
            (LANE_CTRL2, self.cfg.timeouts.wake, Progress::Wake)
        };
        // Even an unconfirmed edge can have reached the PHY. Start the
        // interval after the posted read, before propagating its result.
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
            self.delay.arm(h.now(), self.cfg.timeouts.settle);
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
            posted(&self.regs, VREG_CTRL, 0xff, 0x19)?;
            self.progress = Progress::WaitingEntry;
        }
        let (success, result) = match self.progress {
            Progress::WaitingEntry => (PhyState::Sleeping, self.lanes(h, true).await),
            Progress::Stop => {
                let result = self
                    .lanes(h, false)
                    .await
                    .and_then(|()| verify(&self.regs, LANE_STATUS0, self.mask, self.mask));
                (PhyState::Enabled, result)
            }
            Progress::Idle => return Ok(()),
            Progress::Wake | Progress::Entry => return Err(STATE),
        };
        self.progress = Progress::Idle;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                success
            } else {
                PhyState::Failed
            },
        );
        result
    }
    /// Finish interrupted lane signaling before a PLL or lane shutdown.
    /// Repeat on cancellation. After a fault this also observes any wait
    /// associated with an unconfirmed signal.
    pub async fn settle_ulps(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.clamped {
            return Err(STATE);
        }
        self.finish(h).await
    }
    pub(crate) fn pending_ulps(&self) -> bool {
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
        self.cfg.external || self.pll == PllState::Active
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
        self.settle_ulps(h).await
    }
    fn idle_off<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == PhyState::Clamped {
            return Ok(());
        }
        if self.state != PhyState::Sleeping || self.clamped {
            return Err(STATE);
        }
        self.power_down(h, true)
    }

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
            // While clamped the lanes are already idle. Reassert ULPS
            // before releasing FreezeIO, without waiting for StopState.
            self.signal(h, true)?;
        }
        self.finish(h).await
    }

    fn release<H: Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !self.clamped || self.state != PhyState::Sleeping {
            return Err(STATE);
        }
        // dsi_phy_hw_v3_0_clamp_ctrl. The global freeze signal asserts
        // the clamp. Pulse TX_DCTRL on physical pad 3 for explicit release.
        let m = &self.regs;
        let r = LN_DCTRL.at(3, 0x80);
        let initial = read(m, r)?;
        let base = initial & !1;
        if initial != base {
            posted(m, r, 1, base)?;
            h.fence(Fence::Full);
        }
        let high = posted(m, r, 1, base | 1);
        h.fence(Fence::Full);
        if high != Err(Error::Gone) {
            posted(m, r, 1, base)?;
            h.fence(Fence::Full);
        }
        high?;
        self.clamped = false;
        Ok(())
    }
}
