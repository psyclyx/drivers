//! Global reset and static routing. Linux `cam_tfe_reset`,
//! `cam_tfe_camif_resource_start`, `cam_tfe_top_start`,
//! `cam_tfe_bus_start_wm` and `cam_tfe_bus_start_comp_grp`.
use crate::arena::{Attach, Bases, Secure};
use crate::{
    Config, Error, Fault, Frame, Invalid, Layout, Path, Paths, Result, Unsupported, Wait,
    frame::Frames, irq, regs as r,
};
use hw::{Diag, DmaBuffer, Field, Mmio, Reg, Sleep, lifecycle::enter, wait};

/// Frontend lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Validated but untouched.
    Attached,
    /// Reset pending.
    Resetting,
    /// Static input and bus setup complete.
    Configured,
    /// Accepting output buffers.
    Running,
    /// Quiesced.
    Stopped,
    /// Requires a successful reset before buffer reuse.
    Failed,
    /// Bus disconnected.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Resetting=>Reset,Configured=>Configured,Running=>Running,Stopped=>Stopped,
    Failed=>Failed,Gone=>Failed,
}}

/// Frontend, static capture geometry and leased DMA frames.
pub struct Controller<M, D> {
    pub(crate) regs: M,
    pub(crate) arena: D,
    pub(crate) base: Bases,
    pub(crate) cfg: Config,
    pub(crate) layout: Layout,
    pub(crate) frames: Frames,
    state: State,
    version: Option<u32>,
}
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Validate streams, alignment and the entire device-visible arena
    /// before touching the hardware.
    pub fn new(regs: M, arena: D, cfg: Config) -> Result<Self> {
        Self::mapped(regs, arena, &cfg, &cfg.layout()?)
    }

    pub(crate) fn mapped(regs: M, arena: D, cfg: &Config, layout: &Layout) -> Result<Self> {
        let base = Bases::ordinary(&arena, layout)?;
        Ok(Self::from_parts(regs, arena, cfg, layout, base))
    }
}

impl<M: Mmio, L, D: DmaBuffer, W: Copy + Into<hw::Segment>> Controller<M, Secure<L, D, W>> {
    /// Bind previously protected physical camera storage and optional
    /// metadata. On failure the caller retains both allocations.
    pub fn secure(regs: M, arena: Secure<L, D, W>, cfg: Config) -> Attach<Self, Secure<L, D, W>> {
        let bind = cfg
            .secure_layout()
            .and_then(|layout| Ok((layout, arena.bind(&layout)?)));
        match bind {
            Ok((layout, base)) => Ok(Self::from_parts(regs, arena, &cfg, &layout, base)),
            Err(error) => Err((error, arena)),
        }
    }
}

impl<M: Mmio, D> Controller<M, D> {
    // The secondary in a dual capture borrows the validated bus address.
    // Only the primary owns the DMA mapping and the shared lease table.
    pub(crate) fn from_parts(
        regs: M,
        arena: D,
        cfg: &Config,
        layout: &Layout,
        base: Bases,
    ) -> Self {
        Self {
            regs,
            arena,
            base,
            cfg: *cfg,
            layout: *layout,
            frames: Frames::new(cfg.slots),
            state: State::Attached,
            version: None,
        }
    }
    /// Supplied capture setup.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Validated plane geometry and arena sizes.
    #[must_use]
    pub const fn layout(&self) -> &Layout {
        &self.layout
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last observed hardware revision.
    #[must_use]
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// Recover the arena after stopping all DMA and external references.
    pub fn into_buffers(self) -> D {
        self.arena
    }

    #[inline]
    pub(crate) fn ready(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    fn setup(&self, r: Reg<u32>, value: u32, mask: u32) -> Result<()> {
        self.regs.write(r, value);
        if (read(&self.regs, r)? ^ value) & mask != 0 {
            return Err(Fault::Readback(r.offset).into());
        }
        Ok(())
    }
    fn mask(&self) {
        for i in 0..3 {
            self.regs.write(r::TOP_IRQ_MASK.at(i, 4), 0);
        }
        for i in 0..2 {
            self.regs.write(r::BUS_IRQ_MASK.at(i, 4), 0);
        }
    }
    fn disable(&self) {
        self.mask();
        for p in self.layout.planes() {
            self.regs.write(p.port.reg(r::WM_CFG), 0);
        }
        for path in Path::ALL {
            if self.layout.paths.contains(path.flag()) {
                self.regs
                    .write(r::INPUT_MODULE_CFG.at(path as usize, 0x200), 0);
            }
        }
        self.regs.write(r::PERF_CNT_CFG, 0);
        self.regs.write(r::DIAG_CONFIG, 0);
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        if e == Error::Gone {
            enter(h, &mut self.state, State::Gone);
        } else {
            if self.version.is_some() && !matches!(e, Error::Unsupported(_)) {
                self.disable();
            }
            enter(h, &mut self.state, State::Failed);
        }
        e
    }
    fn clear(&self) -> Result<()> {
        for i in 0..3 {
            let status = read(&self.regs, r::TOP_IRQ_STATUS.at(i, 4))?;
            self.regs.write(r::TOP_IRQ_CLEAR.at(i, 4), status);
        }
        self.regs.write(r::TOP_IRQ_CMD, 1);
        for i in 0..2 {
            let status = read(&self.regs, r::BUS_IRQ_STATUS.at(i, 4))?;
            self.regs.write(r::BUS_IRQ_CLEAR.at(i, 4), status);
        }
        self.regs.write(r::BUS_IRQ_CMD, 1);
        Ok(())
    }
    fn inputs(&self) -> Result<()> {
        if let Some(camif) = self.cfg.camif {
            self.setup(r::CORE_CFG_0, camif.core()?, 0x000c_0107)?;
            if self.cfg.titan_540_v100 {
                let prior = read(&self.regs, r::CORE_CFG_1)?;
                self.setup(r::CORE_CFG_1, prior & !1, 1)?;
            }
            if let Some(pd) = camif.pdaf {
                self.regs.write(r::PDAF_RAW_CROP_WIDTH_CFG, pd.crop[0]);
                self.regs.write(r::PDAF_RAW_CROP_HEIGHT_CFG, pd.crop[1]);
                self.regs.write(r::LINE_SKIP_PATTERN, pd.skip[0]);
                self.regs.write(r::PIXEL_SKIP_PATTERN, pd.skip[1]);
                self.regs.write(r::PERIOD_CFG, pd.period);
            }
            self.regs.write(r::EPOCH_IRQ_CFG, camif.epoch()?);
            self.setup(r::INPUT_MODULE_CFG, camif.module(), 0x0700_0301)?;
            self.regs.write(r::PERF_CNT_CFG, 0x0021_0105);
            self.regs.write(r::DEBUG_CFG, 1);
        } else if self.layout.paths.contains(Paths::RDI2) {
            let prior = read(&self.regs, r::CORE_CFG_0)?;
            self.setup(r::CORE_CFG_0, prior | 4, 4)?;
        }
        for (i, path) in [Path::Rdi0, Path::Rdi1, Path::Rdi2].into_iter().enumerate() {
            if self.layout.paths.contains(path.flag()) {
                self.setup(
                    r::INPUT_MODULE_CFG.at(i + 1, 0x200),
                    1 | (self.cfg.rdi[i].code() << 24),
                    0x0700_0001,
                )?;
                self.regs.write(r::RDI_EPOCH_IRQ.at(i, 0x200), 0x0014_0014);
            }
        }
        self.regs.write(
            r::DIAG_CONFIG,
            self.cfg.diagnostic.map_or(0, |p| 1 | ((p as u32) << 1)),
        );
        Ok(())
    }
    fn bus(&self) -> Result<()> {
        let sync = self.cfg.sync();
        let [first, second] = sync.composite(self.layout.groups);
        self.setup(r::BUS_COMP_CFG_0, first, 0x00ff_00ff)?;
        self.setup(r::BUS_COMP_CFG_1, second, 0xff)?;
        for p in self.layout.planes() {
            let port = p.port;
            let g = p.geometry;
            self.regs.write(port.reg(r::WM_CFG), 0);
            self.regs.write(port.reg(r::WM_BW_LIMIT), 15);
            self.regs.write(port.reg(r::WM_IMAGE_CFG_0), g.size);
            self.setup(port.reg(r::WM_PACKER_CFG), g.packer, 31)?;
            self.regs
                .write(port.reg(r::WM_FRAMEDROP_PERIOD), p.sampling[0]);
            self.regs
                .write(port.reg(r::WM_FRAMEDROP_PATTERN), p.sampling[1]);
            self.regs
                .write(port.reg(r::WM_IRQ_SUBSAMPLE_PERIOD), p.sampling[2]);
            self.regs
                .write(port.reg(r::WM_IRQ_SUBSAMPLE_PATTERN), p.sampling[3]);
        }
        Ok(())
    }
    fn unmask(&self) -> Result<()> {
        let slave = self.cfg.sync().slave();
        let done = if slave {
            0
        } else {
            (u32::from(self.layout.groups) << 8) | u32::from(self.layout.rup)
        };
        self.setup(
            r::BUS_IRQ_MASK,
            irq::BUS_ERRORS | done,
            irq::BUS_ERRORS | 0xff0f,
        )?;
        self.regs.write(
            r::TOP_IRQ_MASK.at(1, 4),
            if slave { 0 } else { self.layout.frame_mask() },
        );
        self.regs.write(r::TOP_IRQ_MASK.at(2, 4), irq::VIOLATIONS);
        self.regs.write(r::TOP_IRQ_MASK, irq::TOP_ERRORS | 2);
        Ok(())
    }
    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H, run: bool) -> Result<()> {
        let version = read(&self.regs, r::HW_VERSION)?;
        self.version = Some(version);
        if self.cfg.expected.is_some_and(|v| v != version) {
            return Err(Unsupported::Version(version).into());
        }
        enter(h, &mut self.state, State::Resetting);
        self.disable();
        self.clear()?;
        self.regs.write(r::TOP_IRQ_MASK, 1);
        self.regs.write(r::GLOBAL_RESET_CMD, 1);
        wait::bit(
            h,
            Wait::Reset,
            &self.regs,
            r::TOP_IRQ_STATUS,
            Field::bit(0),
            true,
            self.cfg.timeouts.reset,
        )
        .await?;
        self.mask();
        self.clear()?;
        if run {
            self.frames.reset();
            self.inputs()?;
            self.bus()?;
            enter(h, &mut self.state, State::Configured);
            self.unmask()?;
            read(&self.regs, r::HW_VERSION)?;
            enter(h, &mut self.state, State::Running);
        } else {
            enter(h, &mut self.state, State::Stopped);
        }
        Ok(())
    }
    /// Reset, configure and enable frame events. Outputs stay disabled
    /// until their first DMA buffers are published.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => (),
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        self.reset(h, true).await.map_err(|e| self.fail(h, e))
    }
    /// Recover by aborting every pending frame. Quiesce the upstream
    /// sources and external dispatcher and end CPU leases first.
    pub async fn recover<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        self.reset(h, true).await.map_err(|e| self.fail(h, e))
    }
    /// Stop and invalidate all frames. Keep mappings live through a
    /// successful reset. Retry after an interrupted transition.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.stop_hw(h).await?;
        self.frames.reset();
        Ok(())
    }
    // Paired writeback releases the common slots only after *both*
    // hardware resets complete. A dropped future preserves the leases.
    pub(crate) async fn stop_hw<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => {
                enter(h, &mut self.state, State::Stopped);
                Ok(())
            }
            State::Gone => Err(Error::Gone),
            _ => self.reset(h, false).await.map_err(|e| self.fail(h, e)),
        }
    }
    /// Poll a frame to completion. A timeout preserves the lease.
    /// For synchronized slave buffers feed [`Self::on_master_irq`] instead.
    pub async fn wait<H: Sleep + Diag + ?Sized>(&mut self, h: &H, f: Frame) -> Result<()> {
        if self.completed(f)? {
            return Ok(());
        }
        if self.cfg.sync().slave() {
            return Err(Unsupported::Sync.into());
        }
        wait::until(h, Wait::Frame, self.cfg.timeouts.frame, || {
            match self.poll(h).and_then(|_| self.completed(f)) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
}
