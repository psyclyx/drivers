//! CSID 530 reset and forwarding path ownership. Linux
//! `cam_tfe_csid_global_reset`, `cam_tfe_csid_reset_retain_sw_reg`,
//! `cam_tfe_csid_init_hw` and `cam_tfe_csid_poll_stop_status`.

use crate::{
    Config, Error, Fault, Halt, Invalid, Path, PathIrq, Paths, Plan, Result, Unsupported, Wait,
    regs as r,
};
use hw::{Bound, Diag, Field, Mmio, Reg, Sleep, lifecycle::enter, wait};

/// Lifecycle of the receiver and its path bank.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Untouched mapping.
    Attached,
    /// Global or path reset in progress.
    Resetting,
    /// Path settings programmed, no traffic requested.
    Ready,
    /// At least one path started, possibly dropping initial frames.
    Running,
    /// Waiting for hardware to stop forwarding.
    Halting,
    /// Receiver disabled and quiescent.
    Stopped,
    /// Global recovery required.
    Failed,
    /// Mapped hardware disappeared.
    Gone,
}
hw::staged! {
    State{
        Attached=>Attached,Resetting=>Reset,Ready=>Configured,Running=>Running,Halting=>Handoff,
        Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
    }
}

/// One CSID window. The prepared plan is immutable across recovery.
pub struct Controller<M> {
    pub(crate) regs: M,
    pub(crate) cfg: Config,
    pub(crate) plan: Plan,
    pub(crate) state: State,
    pub(crate) active: Paths,
    pub(crate) failed: Paths,
    pub(crate) skips: [u8; 4],
    pub(crate) errors: u16,
    version: Option<u32>,
}

#[inline]
pub(crate) fn read<M: Mmio>(m: &M, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        value => Ok(value),
    }
}
impl<M: Mmio> Controller<M> {
    /// Validate all filters, crops and input selections without MMIO.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let plan = cfg.plan()?;
        Ok(Self {
            regs,
            cfg,
            plan,
            state: State::Attached,
            active: Paths::NONE,
            failed: Paths::NONE,
            skips: [0; 4],
            errors: 0,
            version: None,
        })
    }
    /// Current lifecycle stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Input, routes and wait bounds.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Resolved register settings.
    #[must_use]
    pub const fn plan(&self) -> &Plan {
        &self.plan
    }
    /// ID read at attach to the live mapping.
    #[must_use]
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// Started routes, including initial frame drops.
    #[must_use]
    pub const fn active(&self) -> Paths {
        self.active
    }
    /// Isolated paths requiring a path reset.
    #[must_use]
    pub const fn failed_paths(&self) -> Paths {
        self.failed
    }
    /// Receiver framing faults since the last setup.
    #[must_use]
    pub const fn errors(&self) -> u16 {
        self.errors
    }
    /// Remaining input SOFs to skip on this path.
    #[must_use]
    pub const fn skipping(&self, p: Path) -> u8 {
        self.skips[p as usize]
    }
    /// Recover the mapping after shutdown.
    pub fn into_inner(self) -> M {
        self.regs
    }

    pub(crate) fn live(&self) -> Result<()> {
        match self.state {
            State::Running | State::Ready => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    fn populated(&self, p: Path) -> bool {
        p != Path::Ipp || self.cfg.pixel_pipe
    }
    fn mask(&self) {
        self.regs.write(r::TOP_IRQ_MASK, 0);
        self.regs.write(r::RX_IRQ_MASK, 0);
        for p in Path::ALL {
            if self.populated(p) {
                self.regs.write(p.irq(r::PATH_IRQ_MASK), 0);
            }
        }
    }
    fn quiet(&self) {
        self.mask();
        self.regs.write(r::RX_CFG0, 0);
        self.regs.write(r::RX_CFG1, 0);
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        if e == Error::Gone {
            enter(h, &mut self.state, State::Gone);
        } else {
            if self.version.is_some() {
                self.quiet();
            }
            enter(h, &mut self.state, State::Failed);
        }
        self.active = Paths::NONE;
        e
    }
    fn detect(&mut self) -> Result<()> {
        let version = read(&self.regs, r::HW_VERSION)?;
        if self
            .cfg
            .expected
            .is_some_and(|expected| expected != version)
        {
            self.version = None;
            return Err(Unsupported::Version(version).into());
        }
        self.version = Some(version);
        Ok(())
    }

    fn clear(&self) {
        self.regs.write(r::TOP_IRQ_CLEAR, 1);
        self.regs.write(r::RX_IRQ_CLEAR, r::RX_ALL);
        for p in Path::ALL {
            if self.populated(p) {
                self.regs.write(p.irq(r::PATH_IRQ_CLEAR), p.clear_mask());
            }
        }
        self.regs.write(r::IRQ_CMD, 1);
    }

    /// Clear stale completions before each phase. The owner polls
    /// status with the interrupt line synchronized and masked.
    async fn strobe<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        what: Wait,
        bits: u32,
        bound: Bound,
    ) -> Result<()> {
        self.regs.write(r::TOP_IRQ_CLEAR, 1);
        self.regs.write(r::IRQ_CMD, 1);
        self.regs.write(r::RST_STROBES, bits);
        wait::bit(
            h,
            what,
            &self.regs,
            r::TOP_IRQ_STATUS,
            Field::bit(0),
            true,
            bound,
        )
        .await?;
        self.regs.write(r::TOP_IRQ_CLEAR, 1);
        self.regs.write(r::IRQ_CMD, 1);
        Ok(())
    }

    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        enter(h, &mut self.state, State::Resetting);
        self.detect()?;
        self.mask();
        self.clear();
        self.regs.write(r::RX_CFG1, 0x80);
        let t = self.cfg.timeouts;
        self.strobe(h, Wait::Logic, r::RESET_LOGIC, t.logic).await?;
        self.strobe(h, Wait::Registers, r::RESET_REGISTERS, t.reset)
            .await?;
        wait::delay(h, t.settle).await;
        self.clear();
        self.active = Paths::NONE;
        self.failed = Paths::NONE;
        self.skips = [0; 4];
        self.errors = 0;
        read(&self.regs, r::HW_VERSION)?;
        Ok(())
    }

    fn confirm(&self, reg: Reg<u32>, expected: u32) -> Result<()> {
        let observed = self.regs.read(reg);
        // An inclusive single-pixel crop at coordinate 65535 is all
        // ones. Distinguish it from removal using the revision register.
        if observed == u32::MAX {
            read(&self.regs, r::HW_VERSION)?;
        }
        if observed != expected {
            return Err(Fault::Readback {
                offset: reg.offset,
                observed,
            }
            .into());
        }
        Ok(())
    }

    /// `cam_tfe_csid_init_config_pxl_path` and
    /// `cam_tfe_csid_init_config_rdi_path`. Configure with forwarding
    /// disabled until the caller arms all destination buffers.
    fn program(&self, p: Path) -> Result<()> {
        let s = self.plan.program(p)?;
        self.regs.write(p.reg(r::PATH_CFG0), s.cfg & !(1 << 31));
        self.regs.write(p.reg(r::PATH_CFG1), 2);
        if let Some([x, y]) = s.window {
            self.regs.write(r::IPP_HCROP, x);
            self.regs.write(r::IPP_VCROP, y);
            self.confirm(r::IPP_HCROP, x)?;
            self.confirm(r::IPP_VCROP, y)?;
        }
        self.regs.write(p.recovery(), 9);
        self.regs.write(p.reg(r::PATH_CTRL), s.mode.control());
        self.regs.write(p.reg(r::PATH_CFG0), s.cfg);
        self.confirm(p.reg(r::PATH_CFG0), s.cfg)
    }

    async fn setup<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.reset(h).await?;
        self.regs.write(r::RX_CFG0, self.plan.rx);
        self.regs.write(r::RX_CFG1, 0x41);
        self.regs.write(r::RX_CAPTURE_CTRL, self.plan.capture);
        for p in Path::ALL {
            if self.plan.paths.intersects(p.flag()) {
                self.program(p)?;
            }
        }
        self.strobe(h, Wait::Logic, r::RESET_LOGIC, self.cfg.timeouts.logic)
            .await?;
        self.clear();
        self.confirm(r::RX_CFG0, self.plan.rx)?;
        self.confirm(r::RX_CFG1, 0x41)?;
        self.regs.write(r::RX_IRQ_MASK, self.plan.irq.0);
        Ok(())
    }

    /// Reset and prepare the receiver without resuming any path.
    /// A full setup after interruption assumes the source is idle.
    pub async fn configure<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        self.setup(h).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }

    /// Configure and immediately resume all paths.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.configure(h).await?;
        self.resume(h, self.plan.paths)
    }

    /// Start selected prepared paths at a frame boundary.
    pub fn resume<H: Diag + ?Sized>(&mut self, h: &H, paths: Paths) -> Result<()> {
        self.live()?;
        if paths.is_empty()
            || !self.plan.paths.contains(paths)
            || self.active.intersects(paths)
            || self.failed.intersects(paths)
        {
            return Err(Invalid::Paths(paths.0).into());
        }
        read(&self.regs, r::HW_VERSION).map_err(|e| self.fail(h, e))?;
        for p in Path::ALL {
            if !paths.intersects(p.flag()) {
                continue;
            }
            let s = self.plan.program(p)?;
            self.skips[p as usize] = s.skip;
            self.regs.write(p.irq(r::PATH_IRQ_CLEAR), p.clear_mask());
            self.regs.write(r::IRQ_CMD, 1);
            let mut mask = s.irq;
            if s.skip > 0 {
                mask |= PathIrq::SOF;
            }
            self.regs.write(p.irq(r::PATH_IRQ_MASK), mask.0);
            if s.skip == 0 {
                self.regs.write(p.reg(r::PATH_CTRL), s.mode.resume());
            }
        }
        self.active |= paths;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    async fn halted<H: Sleep + Diag + ?Sized>(&self, h: &H, p: Path) -> Result<()> {
        wait::bit(
            h,
            Wait::Halt(p as u8),
            &self.regs,
            p.status(),
            Field::bit(0),
            true,
            self.cfg.timeouts.halt,
        )
        .await?;
        Ok(())
    }

    async fn quiesce<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        paths: Paths,
        how: Halt,
    ) -> Result<()> {
        for p in Path::ALL {
            if !paths.intersects(p.flag()) {
                continue;
            }
            let program = self.plan.program(p)?;
            self.regs.write(p.irq(r::PATH_IRQ_MASK), 0);
            if let Some(cmd) = program.mode.halt(how) {
                self.regs.write(p.reg(r::PATH_CTRL), cmd);
            }
        }
        for p in Path::ALL {
            if !paths.intersects(p.flag()) {
                continue;
            }
            self.halted(h, p).await?;
            self.skips[p as usize] = 0;
        }
        self.active = self.active.without(paths);
        Ok(())
    }

    fn restore<H: Diag + ?Sized>(&mut self, h: &H) {
        let state = if self.active.is_empty() {
            State::Ready
        } else {
            State::Running
        };
        enter(h, &mut self.state, state);
    }

    /// Halt one or more running paths, leaving the others undisturbed.
    /// Boundary halt on a slave waits for the associated master.
    pub async fn halt<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        paths: Paths,
        how: Halt,
    ) -> Result<()> {
        self.live()?;
        if paths.is_empty() || !self.active.contains(paths) {
            return Err(Invalid::Paths(paths.0).into());
        }
        enter(h, &mut self.state, State::Halting);
        self.quiesce(h, paths, how)
            .await
            .map_err(|e| self.fail(h, e))?;
        self.restore(h);
        Ok(())
    }

    async fn reset_one<H: Sleep + Diag + ?Sized>(&mut self, h: &H, p: Path) -> Result<()> {
        self.halted(h, p).await?;
        self.regs.write(p.irq(r::PATH_IRQ_MASK), 0);
        self.regs.write(p.irq(r::PATH_IRQ_CLEAR), p.clear_mask());
        self.regs.write(r::IRQ_CMD, 1);
        self.regs.write(p.reg(r::PATH_RST_STROBES), p.reset_bits());
        wait::bit(
            h,
            Wait::Path(p as u8),
            &self.regs,
            p.irq(r::PATH_IRQ_STATUS),
            Field::bit(1),
            true,
            self.cfg.timeouts.reset,
        )
        .await?;
        self.regs.write(p.irq(r::PATH_IRQ_CLEAR), PathIrq::RESET.0);
        self.regs.write(r::IRQ_CMD, 1);
        self.program(p)?;
        self.failed = self.failed.without(p.flag());
        self.skips[p as usize] = 0;
        Ok(())
    }

    /// Reset and reprogram one halted path, including a path isolated
    /// by FIFO overflow. Call [`Self::resume`] separately.
    pub async fn reset_path<H: Sleep + Diag + ?Sized>(&mut self, h: &H, p: Path) -> Result<()> {
        self.live()?;
        if self.active.intersects(p.flag()) {
            return Err(Invalid::Paths(p.flag().0).into());
        }
        self.plan.program(p)?;
        enter(h, &mut self.state, State::Resetting);
        self.reset_one(h, p).await.map_err(|e| self.fail(h, e))?;
        self.restore(h);
        Ok(())
    }

    /// Abort any active streams, disable the receiver and reset. An
    /// interrupted command can also be recovered with this operation.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state == State::Running {
            self.halt(h, self.active, Halt::Immediate).await?;
        }
        if self.version.is_some() {
            self.quiet();
        }
        self.reset(h).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}

impl Path {
    pub(crate) const fn clear_mask(self) -> u32 {
        match self {
            Self::Ipp => 0x3_ffff,
            _ => r::PATH_ALL,
        }
    }
}
