//! Program, route, enable and restore in the order of
//! `cam_top_tpg_ver1_start` and `cam_top_tpg_ver1_stop`.
use crate::{Config, Error, Fault, Invalid, Plan, Result, Unsupported, Wait, regs as r};
use hw::{Diag, Field, Mmio, Reg, Sleep, lifecycle::enter, wait};

/// Generator lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No accesses yet.
    Attached,
    /// Programmed and committed to the shared mux.
    Configured,
    /// Sending packets.
    Running,
    /// Disabled and mux restored.
    Stopped,
    /// Verify shutdown using [`Controller::stop`].
    Failed,
    /// A mapping disappeared.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Configured=>Configured,Running=>Running,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

/// One generator and one independently supplied TOP mapping.
pub struct Controller<M, T = M> {
    regs: M,
    top: T,
    cfg: Config,
    plan: Plan,
    version: Option<u32>,
    restore: Option<bool>,
    state: State,
}

#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<M: Mmio, T: Mmio> Controller<M, T> {
    /// Validate all requests without touching the device.
    pub fn new(regs: M, top: T, cfg: Config) -> Result<Self> {
        let plan = cfg.plan()?;
        Ok(Self {
            regs,
            top,
            cfg,
            plan,
            version: None,
            restore: None,
            state: State::Attached,
        })
    }
    /// Supplied program.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Current lifecycle stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last observed revision.
    #[must_use]
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// Return both mappings. Stop the generator first.
    pub fn into_inner(self) -> (M, T) {
        (self.regs, self.top)
    }

    fn program(&self) {
        self.regs.write(r::LFSR_SEED, self.cfg.seed);
        for (slot, &[size, dt, payload]) in self.plan.slots.iter().enumerate() {
            // cam_top_tpg101.h names every bank member explicitly. A
            // 0x10 stride would alias the next field of the first slot.
            self.regs.write(r::GEOMETRY.at(slot, 4), size);
            self.regs.write(r::DT.at(slot, 4), dt);
            self.regs.write(r::PAYLOAD.at(slot, 4), payload);
        }
        self.regs.write(r::VC_CFG0, self.plan.vc[0]);
        self.regs.write(r::VC_CFG1, self.plan.vc[1]);
        self.regs.write(r::COLOR_BAR_CFG, self.cfg.bars.word());
        self.regs.write(r::COMMON_GEN_CFG, self.plan.phase);
        self.regs.write(r::VBI_CFG, self.cfg.blanking.vbi);
    }
    fn route(&self, current: u32, enabled: bool) -> Result<()> {
        let mask = self.plan.mux;
        let next = if enabled {
            current | mask
        } else {
            current & !mask
        };
        if next != current {
            self.top.write(r::MUX, next);
            let actual = read(&self.top, r::MUX)?;
            if (actual ^ next) & mask != 0 {
                return Err(Fault::Mux(actual).into());
            }
        }
        Ok(())
    }
    async fn enable<H: Sleep + Diag + ?Sized>(&self, h: &H, on: bool) -> Result<()> {
        self.regs
            .write(r::CTRL, if on { self.plan.ctrl } else { 0 });
        let control = wait::bit(
            h,
            Wait::Enable,
            &self.regs,
            r::CTRL,
            Field::bit(0),
            on,
            self.cfg.timeouts.enable,
        )
        .await?;
        if on && control & 0x3f != self.plan.ctrl {
            return Err(Fault::Control(control).into());
        }
        Ok(())
    }
    async fn start_inner<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let version = read(&self.regs, r::HW_VERSION)?;
        self.version = Some(version);
        if self.cfg.expected.is_some_and(|v| v != version) {
            return Err(Unsupported::Version(version).into());
        }
        if read(&self.regs, r::CTRL)? & 1 != 0 {
            return Err(Invalid::Busy.into());
        }
        self.program();
        let current = read(&self.top, r::MUX)?;
        self.restore = Some(current & self.plan.mux != 0);
        self.route(current, true)?;
        enter(h, &mut self.state, State::Configured);
        self.enable(h, true).await?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    async fn shutdown<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if let Some(on) = self.restore {
            self.enable(h, false).await?;
            self.route(read(&self.top, r::MUX)?, on)?;
            self.restore = None;
        }
        Ok(())
    }
    fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        let state = if e == Error::Gone {
            State::Gone
        } else {
            State::Failed
        };
        enter(h, &mut self.state, state);
        e
    }
    /// Select the source and start frames. Exclude all concurrent TOP mux
    /// writers through the call. Use [`Self::stop`] after cancellation.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped => (),
            _ => return Err(Invalid::State.into()),
        }
        if let Err(e) = self.start_inner(h).await {
            if e != Error::Gone {
                self.shutdown(h).await.map_err(|f| self.fail(h, f))?;
            }
            return Err(self.fail(h, e));
        }
        Ok(())
    }
    /// Disable packets before restoring the previous selection. Exclude
    /// all concurrent TOP mux writers through the call. Retry after a
    /// failed readback before releasing clocks or mappings.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        self.shutdown(h).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
