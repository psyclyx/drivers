//! Linux `cam_csiphy_reset`, `cam_csiphy_config_dev` and
//! `cam_csiphy_update_lane`. Sensor streams stay disabled across reset.

use crate::{Config, Error, Fault, Invalid, Irq, Plan, Result, Wait, irq, lanes, regs as r};
use csi2::Phy;
use hw::{Diag, Field, Mmio, Sleep, lifecycle::enter, wait};

/// Receiver lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No access yet.
    Attached,
    /// Draining old receivers or pulsing reset.
    Resetting,
    /// Programming analogue configuration or changing active lanes.
    Configuring,
    /// Programmed, all sources disabled.
    Ready,
    /// One or more sources active.
    Running,
    /// Reset and quiescent.
    Stopped,
    /// Recover with a full reset before use.
    Failed,
    /// Mapping disappeared.
    Gone,
}
hw::staged! {
    State{
        Attached=>Attached,Resetting=>Reset,Configuring=>Handoff,Ready=>Configured,
        Running=>Running,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
    }
}

/// One CSIPHY instance with exclusive control of all its sources.
pub struct Controller<M> {
    pub(crate) regs: M,
    pub(crate) state: State,
    pub(crate) pending: Irq,
    cfg: Config,
    plan: Plan,
    active: u8,
}

impl<M: Mmio> Controller<M> {
    /// Check lane ownership and timing without accessing the device.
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
    /// Controller lifecycle.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Hardware parameters.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Resolved timing and lane ownership.
    #[must_use]
    pub const fn plan(&self) -> &Plan {
        &self.plan
    }
    /// Last confirmed active source bitmap, meaningful in Ready and Running.
    #[must_use]
    pub const fn active(&self) -> u8 {
        self.active
    }
    /// Return the mapping after stopping.
    pub fn into_inner(self) -> M {
        self.regs
    }

    fn read_lanes(&self) -> Result<u8> {
        let v = self.regs.read(r::LANE_ENABLE);
        if v == u32::MAX {
            Err(Error::Gone)
        } else {
            Ok(v as u8)
        }
    }

    async fn enable<H: Sleep + Diag + ?Sized>(&self, h: &H, lanes: u8) -> Result<()> {
        self.regs.write(r::LANE_ENABLE, u32::from(lanes));
        wait::field(
            h,
            Wait::Enable(lanes),
            &self.regs,
            r::LANE_ENABLE,
            Field::new(0, 8),
            u32::from(lanes),
            self.cfg.timeouts.enable,
        )
        .await?;
        Ok(())
    }

    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        enter(h, &mut self.state, State::Resetting);
        self.read_lanes()?;
        irq::masks(&self.regs, &irq::BANKS, [0; 11]);
        self.enable(h, 0).await?;
        self.active = 0;
        wait::delay(h, self.cfg.timeouts.drain).await;
        self.regs.write(r::CMN_CTRL6, 0);
        self.regs.write(r::CMN_CTRL7, 0);
        self.regs.write(r::CMN_CTRL0, 1);
        wait::delay(h, self.cfg.timeouts.reset).await;
        self.regs.write(r::CMN_CTRL0, 0);
        irq::take(&self.regs, &irq::BANKS)?;
        self.read_lanes()?;
        Ok(())
    }

    async fn program<H: Sleep + Diag + ?Sized>(&mut self, h: &H, active: u8) -> Result<()> {
        let lanes = self.plan.lanes(active)?;
        self.reset(h).await?;
        enter(h, &mut self.state, State::Configuring);
        self.enable(h, lanes).await?;
        self.regs.write(r::CMN_CTRL6, 1);
        self.regs.write(r::CMN_CTRL7, 0x52);
        self.regs.write(r::CMN_CTRL0, 3);
        wait::delay(h, self.cfg.timeouts.reset).await;
        match self.cfg.first.lanes.phy() {
            Phy::Dphy => {
                self.regs.write(r::CMN_CTRL0, 2);
                lanes::pairs(&self.regs, &self.plan);
            }
            Phy::Cphy => {
                self.regs.write(r::CMN_CTRL0, 0x0e);
                lanes::trios(&self.regs, h, &self.plan, self.cfg.timeouts.tune).await;
            }
        }
        irq::take(&self.regs, &irq::BANKS)?;
        irq::masks(&self.regs, &irq::BANKS, self.cfg.irqs);
        self.confirm(lanes)
    }

    fn confirm(&self, expected: u8) -> Result<()> {
        let observed = self.read_lanes()?;
        if observed != expected {
            return Err(Fault::Lanes { expected, observed }.into());
        }
        Ok(())
    }

    fn finish<H: Diag + ?Sized>(&mut self, h: &H, r: Result<()>, next: State) -> Result<()> {
        if let Err(e) = r {
            if e == Error::Gone {
                enter(h, &mut self.state, State::Gone);
            } else {
                irq::masks(&self.regs, &irq::BANKS, [0; 11]);
                self.regs.write(r::LANE_ENABLE, 0);
                enter(h, &mut self.state, State::Failed);
            }
            return Err(e);
        }
        enter(h, &mut self.state, next);
        Ok(())
    }

    fn activated<H: Diag + ?Sized>(&mut self, h: &H, r: Result<()>, active: u8) -> Result<()> {
        let state = if active == 0 {
            State::Ready
        } else {
            State::Running
        };
        self.finish(h, r, state)?;
        self.active = active;
        Ok(())
    }

    /// Fully reset, program and enable all configured sources.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.start_selected(h, self.plan.sources()).await
    }

    /// Start with only the requested source slots enabled. Zero keeps
    /// the prepared receiver idle. A full restart requires quiet sensors.
    pub async fn start_selected<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        active: u8,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        self.plan.lanes(active)?;
        let r = self.program(h, active).await;
        self.activated(h, r, active)
    }

    /// Activate a subset of preconfigured inputs without resetting
    /// unrelated active lanes. Stop each disabled source first.
    pub async fn set_active<H: Sleep + Diag + ?Sized>(&mut self, h: &H, active: u8) -> Result<()> {
        match self.state {
            State::Running | State::Ready => {}
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        let expected = self.plan.lanes(self.active)?;
        let lanes = self.plan.lanes(active)?;
        enter(h, &mut self.state, State::Configuring);
        let result = async {
            self.confirm(expected)?;
            self.enable(h, lanes).await
        }
        .await;
        self.activated(h, result, active)
    }

    /// Mask all status banks, drain lanes and pulse reset before
    /// releasing the mapping and clocks. Safe after cancellation.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        let result = self.reset(h).await;
        self.finish(h, result, State::Stopped)
    }
}
