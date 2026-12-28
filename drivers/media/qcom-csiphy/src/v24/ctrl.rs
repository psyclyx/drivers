//! `CAM_START_DEV` and `CAM_STOP_DEV` of `cam_csiphy_core.c` on the 2.4.0
//! tables: reset stays asserted while the lanes are programmed and is
//! released last.

use super::lanes::Bank;
use super::regs as r;
use super::wire::{Config, Plan, Program};
use crate::irq::{self, Banks};
use crate::{Error, Fault, Invalid, Irq, IrqHandle, Result, State, Wait};
use csi2::Phy;
use hw::{Diag, Mmio, Sleep, lifecycle::enter, wait};

const BANKS: Banks = Banks {
    mask: r::IRQ_MASK,
    clear: r::IRQ_CLEAR,
    status: r::IRQ_STATUS,
    command: r::GLOBAL_IRQ_CMD,
};

/// One CSIPHY 2.4.0 with exclusive control of its sources.
pub struct Controller<M> {
    regs: M,
    state: State,
    pending: Irq,
    cfg: Config,
    plan: Plan,
    active: u8,
}

impl<M: Mmio> Controller<M> {
    /// Check lane ownership and tuning without accessing the device.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let plan = cfg.plan()?;
        Ok(Self {
            regs,
            state: State::Attached,
            pending: Irq::EMPTY,
            cfg,
            plan,
            active: 0,
        })
    }
    /// Lifecycle.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Resolved lanes and tuning.
    #[must_use]
    pub const fn plan(&self) -> &Plan {
        &self.plan
    }
    /// Last confirmed active sources.
    #[must_use]
    pub const fn active(&self) -> u8 {
        self.active
    }
    /// Return the mapping after stopping.
    pub fn into_inner(self) -> M {
        self.regs
    }

    fn lanes(&self) -> Result<u32> {
        match self.regs.read(r::LANE_ENABLE) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    fn confirm(&self, active: u8) -> Result<()> {
        let expected = self.plan.lanes(active)?;
        let observed = self.lanes()? as u8;
        if observed != expected {
            return Err(Fault::Lanes { expected, observed }.into());
        }
        Ok(())
    }

    // linux: cam_csiphy_reset()
    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        enter(h, &mut self.state, State::Resetting);
        self.lanes()?;
        irq::masks(&self.regs, &BANKS, [0; 11]);
        self.regs.write(r::LANE_ENABLE, 0);
        self.active = 0;
        self.regs.write(r::CMN_CTRL0, 1);
        wait::delay(h, self.cfg.timeouts.reset).await;
        self.lanes()?;
        Ok(())
    }

    // linux: cam_csiphy_config_dev()
    async fn source<H: Sleep + Diag + ?Sized>(&self, h: &H, p: &Program) -> Result<()> {
        let lanes = self.lanes()? as u8 | p.enable;
        self.regs.write(r::LANE_ENABLE, u32::from(lanes));
        let t = &self.cfg.timeouts;
        let regs = &self.regs;
        let input = p.source.input;
        let second = p.enable & crate::regs::SPLIT_CLOCK != 0 && self.plan.split;
        for i in 0..input.lanes.count() {
            let Some(physical) = input.lanes.physical(i) else {
                break;
            };
            let n = usize::from(physical) * 2;
            match p.tuning {
                Some(tuning) => {
                    Bank { regs, n: n + 1 }
                        .trio(h, t, input.settle, tuning)
                        .await;
                }
                None => {
                    Bank { regs, n }
                        .data(h, t, second, input.settle as u8, p.source.skew)
                        .await;
                }
            }
        }
        if self.plan.phy == Phy::Dphy {
            let n = if second { 6 } else { 7 };
            Bank { regs, n }
                .clock(h, t, second, input.settle as u8, p.source.skew)
                .await;
        }
        Ok(())
    }

    async fn sources<H: Sleep + Diag + ?Sized>(&self, h: &H, which: u8) -> Result<()> {
        for (i, p) in self.plan.sources.iter().enumerate() {
            if let (Some(p), true) = (p, which & (1 << i) != 0) {
                self.source(h, p).await?;
            }
        }
        Ok(())
    }

    // linux: csiphy_common_reg_2_4_0, __csiphy_prgm_common_data()
    async fn common<H: Sleep + ?Sized>(&self, h: &H, on: bool) {
        let gate = |v: u32| if on { v } else { 0 };
        self.regs.write(r::CMN_CTRL33, 0);
        self.regs.write(
            r::CMN_CTRL35,
            match self.plan.phy {
                Phy::Dphy => 0,
                Phy::Cphy => gate(0x0e),
            },
        );
        wait::delay(h, self.cfg.timeouts.common).await;
        self.regs.write(r::CMN_CTRL7, gate(0x7a));
        self.regs.write(r::CMN_CTRL6, gate(1));
    }

    async fn bring_up<H: Sleep + Diag + ?Sized>(&mut self, h: &H, active: u8) -> Result<()> {
        self.reset(h).await?;
        enter(h, &mut self.state, State::Configuring);
        wait::field(
            h,
            Wait::Refgen,
            &self.regs,
            r::REFGEN_STATUS,
            r::REFGEN_READY,
            1,
            self.cfg.timeouts.refgen,
        )
        .await?;
        self.common(h, true).await;
        self.sources(h, active).await?;
        // linux: cam_csiphy_cphy_irq_config()
        irq::masks(&self.regs, &BANKS, self.cfg.irqs);
        wait::delay(h, self.cfg.timeouts.irq).await;
        // linux: cam_csiphy_release_from_reset_state()
        self.regs.write(r::CMN_CTRL0, self.plan.release());
        wait::delay(h, self.cfg.timeouts.release).await;
        self.confirm(active)
    }

    fn finish<H: Diag + ?Sized>(&mut self, h: &H, r: Result<()>, next: State) -> Result<()> {
        if let Err(e) = r {
            if e == Error::Gone {
                enter(h, &mut self.state, State::Gone);
            } else {
                irq::masks(&self.regs, &BANKS, [0; 11]);
                self.regs.write(r::LANE_ENABLE, 0);
                enter(h, &mut self.state, State::Failed);
            }
            return Err(e);
        }
        enter(h, &mut self.state, next);
        Ok(())
    }

    fn activated<H: Diag + ?Sized>(&mut self, h: &H, r: Result<()>, active: u8) -> Result<()> {
        let next = if active == 0 {
            State::Ready
        } else {
            State::Running
        };
        self.finish(h, r, next)?;
        self.active = active;
        Ok(())
    }

    /// Reset, program the chosen sources and release reset. Keep every
    /// sensor idle until this returns.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H, active: u8) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Running => return Err(Invalid::State.into()),
            _ => {}
        }
        self.plan.lanes(active)?;
        let r = self.bring_up(h, active).await;
        self.activated(h, r, active)
    }

    /// Change the running sources without a reset. A new source is
    /// programmed on its own lanes, a stopped one loses its enables. Quiet
    /// the sensors concerned first.
    pub async fn set_active<H: Sleep + Diag + ?Sized>(&mut self, h: &H, active: u8) -> Result<()> {
        match self.state {
            State::Running | State::Ready => {}
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        self.plan.lanes(active)?;
        let before = self.active;
        enter(h, &mut self.state, State::Configuring);
        let r = async {
            self.confirm(before)?;
            let kept = self.plan.lanes(before & active)?;
            // linux: cam_csiphy_update_lane_selection()
            self.regs.write(r::LANE_ENABLE, u32::from(kept));
            self.sources(h, active & !before).await?;
            self.confirm(active)
        }
        .await;
        self.activated(h, r, active)
    }

    /// Clear the common block, disable all lanes and hold reset. Safe after
    /// a cancelled start.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        self.common(h, false).await;
        let r = self.reset(h).await;
        self.finish(h, r, State::Stopped)
    }

    /// Low five bits of a trio's receiver state. Linux reports anything but
    /// 0 and 8 after start.
    pub fn trio_status(&self, trio: u8) -> Result<u8> {
        if trio > 2 {
            return Err(Invalid::Mapping(trio).into());
        }
        match self
            .regs
            .read(r::lane(usize::from(trio) * 2 + 1, r::TRIO_STATUS))
        {
            u32::MAX => Err(Error::Gone),
            v => Ok(v as u8 & 0x1f),
        }
    }

    /// Mapping for the interrupt context.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(self.regs.clone(), &BANKS)
    }
    /// Consume one acknowledged snapshot. Returns whether it held a status.
    #[inline]
    pub fn on_irq(&mut self, snapshot: Result<Irq>) -> Result<bool> {
        irq::accept(&mut self.state, &mut self.pending, snapshot)
    }
    /// Service an unshared, polled status bank.
    #[inline]
    pub fn poll(&mut self) -> Result<bool> {
        match self.state {
            State::Ready | State::Running => self.on_irq(irq::take(&self.regs, &BANKS)),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    /// Return and clear the status observed since the previous call.
    #[inline]
    #[must_use]
    pub fn take_events(&mut self) -> Irq {
        core::mem::take(&mut self.pending)
    }
}
