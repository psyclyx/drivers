//! Composition into memory through WB2.
//! linux: sde_encoder_phys_wb.c and sde_hw_wb.c.
use crate::{
    Error, Frame, Invalid, Pipes, Result, Stage, Timeouts, Wait,
    arbiter::{self, Flush},
    bus::{self, WRITER},
    format::{Layout, Memory, Packing},
    path::{Path, interrupts, revision},
    pipe::{Usage, origin, size},
    read,
    regs::{
        CTL_FLUSH, CTL_START, CTL_WB_FLUSH, INTR_CLEAR, INTR_EN, INTR_STATUS, WB_ALPHA_X_VALUE,
        WB_CDP_CNTL, WB_CLK_CTRL, WB_CREQ_LUT_0, WB_CREQ_LUT_1, WB_DANGER_LUT,
        WB_DST_ADDR_SW_STATUS, WB_DST_FORMAT, WB_DST_OP_MODE, WB_DST_PACK_PATTERN,
        WB_DST_WRITE_CONFIG, WB_DST_YSTRIDE0, WB_DST_YSTRIDE1, WB_DST0_ADDR, WB_DST1_ADDR,
        WB_DST2_ADDR, WB_DST3_ADDR, WB_MUX, WB_OUT_IMAGE_SIZE, WB_OUT_SIZE, WB_OUT_XY, WB_QOS_CTRL,
        WB_SAFE_LUT, WB_TS_WR_CLIENT,
    },
    update,
};
use hw::{Barrier, Diag, Fence, Hal, Mmio, Sleep, lifecycle::enter, wait};
use scanout::{Image, Rect};

/// End of a WB2 frame.
const DONE: u32 = 1 << 4;
/// Writeback update bit of CTL_FLUSH. linux: WB_IDX.
const WRITEBACK: u32 = 1 << 16;
/// WB2 in the masks of a control path.
const WB2: u32 = 1 << 2;

/// Linear destination of a composition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Target<'a> {
    /// Packed RGB buffer. Pixels become opaque.
    pub image: &'a Image,
    /// Part of the image that receives the composition. Its size is the
    /// size of the scene.
    pub rect: Rect,
}
impl<'a> Target<'a> {
    /// The whole image.
    #[must_use]
    pub const fn new(image: &'a Image) -> Self {
        Self {
            image,
            rect: Rect::from_size(image.width, image.height),
        }
    }
}

/// Writeback configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Setup {
    /// Highest memory bank bit selector, the same as in [`crate::Config`].
    pub bank: u8,
    /// Pipes of this path. No other path may own them.
    pub pipes: Pipes,
    /// Bounded waits.
    pub timeouts: Timeouts,
}

/// CTL2 with LM4 and LM5, the third merger and WB2.
pub struct Writeback<M, V = M> {
    m: M,
    vbif: V,
    cfg: Setup,
    state: Stage,
    pending: bool,
}
impl<M: Mmio, V: Mmio> Writeback<M, V> {
    /// Check the configuration without touching either window.
    pub fn new(mdss: M, vbif: V, cfg: Setup) -> Result<Self> {
        if !cfg.timeouts.valid() || !matches!(cfg.bank, 2 | 3) || cfg.pipes == Pipes::NONE {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(Self {
            m: mdss,
            vbif,
            cfg,
            state: Stage::Attached,
            pending: false,
        })
    }
    /// Release both windows.
    #[must_use]
    pub fn into_registers(self) -> (M, V) {
        (self.m, self.vbif)
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> Stage {
        self.state
    }
    /// A frame is still being written.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.pending
    }
    fn path(&self, bounds: Rect) -> Result<Path> {
        Path::new(2, bounds, self.cfg.pipes, Usage::Offline)
    }
    fn fail<T>(&mut self, h: &impl Diag, r: Result<T>) -> Result<T> {
        if r.is_err() {
            enter(h, &mut self.state, Stage::Failed);
        }
        r
    }
    async fn prepare(&self, h: &(impl Sleep + Diag)) -> Result<()> {
        let (m, t) = (&self.m, &self.cfg.timeouts);
        interrupts(m, INTR_EN, DONE, false)?;
        self.path(Rect::from_size(1, 1))?.reset(h, m, t).await?;
        bus::clocks(m, self.cfg.pipes, true)?;
        update(m, WB_CLK_CTRL, 1, 1)?;
        bus::setup(h, &self.vbif, self.cfg.pipes, Usage::Offline, true, t.halt).await?;
        update(m, WB_CLK_CTRL, 1, 0)?;
        bus::clocks(m, self.cfg.pipes, false)?;
        bus::layout(m, self.cfg.bank)?;
        m.write(INTR_CLEAR, DONE);
        interrupts(m, INTR_EN, DONE, true)
    }
    /// Set up the control path and the bus. Nothing is fetched yet.
    pub async fn start(&mut self, h: &(impl Sleep + Diag)) -> Result<()> {
        if !matches!(self.state, Stage::Attached | Stage::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        revision(&self.m)?;
        enter(h, &mut self.state, Stage::Starting);
        let r = self.prepare(h).await;
        self.fail(h, r)?;
        enter(h, &mut self.state, Stage::Running);
        Ok(())
    }
    /// Hand the next frame, or a stopped path, to its vote client.
    /// linux: sde_hw_ctl_cesta_flush.
    pub async fn hand_over(&self, h: &(impl Sleep + Diag), flush: &Flush) -> Result<()> {
        if !matches!(self.state, Stage::Running | Stage::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        let path = self.path(Rect::from_size(1, 1))?;
        arbiter::hand_over(h, &self.m, &path.ctl(&self.m), path.index, flush).await
    }
    /// linux: sde_hw_wb_setup_format, sde_hw_wb_roi, sde_hw_wb_setup_qos_lut
    /// and sde_hw_wb_setup_cdp.
    fn target(&self, target: &Target<'_>, format: Packing, memory: Memory, buffer: u32) {
        let m = &self.m;
        for (r, v) in [
            // The non-realtime rows of the tables in the device tree.
            (WB_DANGER_LUT, 0),
            (WB_SAFE_LUT, 0xffff),
            (WB_CREQ_LUT_0, 0),
            (WB_CREQ_LUT_1, 0),
            (WB_TS_WR_CLIENT, 0),
            (WB_QOS_CTRL, 1),
            (
                WB_OUT_IMAGE_SIZE,
                target.image.width | target.image.height << 16,
            ),
            (WB_OUT_XY, origin(target.rect)),
            (WB_CDP_CNTL, 8),
            (WB_ALPHA_X_VALUE, 0xff),
            (WB_DST_FORMAT, format.format),
            (WB_DST_OP_MODE, 0),
            (WB_DST_PACK_PATTERN, format.unpack),
            (WB_DST_YSTRIDE0, memory.strides[0]),
            (WB_DST_YSTRIDE1, 0),
            (WB_OUT_SIZE, size(target.rect)),
            (WB_DST_WRITE_CONFIG, 0),
            (WB_DST_ADDR_SW_STATUS, 0),
            (WB_DST0_ADDR, memory.addresses[0]),
            (WB_DST1_ADDR, 0),
            (WB_DST2_ADDR, 0),
            (WB_DST3_ADDR, 0),
            (WB_MUX, buffer),
        ] {
            m.write(r, v);
        }
    }
    /// Compose one frame into memory. Keep the sources and the destination
    /// mapped until [Self::poll] returns true. The destination belongs to
    /// the device until then.
    pub fn submit(
        &mut self,
        h: &impl Barrier,
        frame: &Frame<'_>,
        target: &Target<'_>,
    ) -> Result<()> {
        let image = Rect::from_size(target.image.width, target.image.height);
        if target.rect.intersect(&image) != Some(target.rect) || image.height() > 0xffff {
            return Err(Error::Invalid(Invalid::Mapping));
        }
        let format = Packing::write(target.image.format)?;
        let memory = Memory::calculate(target.image, Layout::Linear)?;
        let scene = target.rect.translate(-target.rect.x1, -target.rect.y1);
        let path = self.path(scene)?;
        frame.validate(scene, self.cfg.pipes)?;
        if self.state != Stage::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let m = &self.m;
        if self.pending || path.busy(m)? {
            return Err(Error::Invalid(Invalid::Busy));
        }
        path.check(m, &self.vbif, 1 << WRITER)?;
        let ctl = path.ctl(m);
        self.target(target, format, memory, path.buffer());
        path.route(m, 0, WB2);
        let bits = path.compose(m, frame)?;
        ctl.write(CTL_WB_FLUSH, WB2);
        m.write(INTR_CLEAR, DONE);
        self.pending = true;
        h.fence(Fence::Full);
        ctl.write(CTL_FLUSH, bits | WRITEBACK);
        h.fence(Fence::Full);
        ctl.write(CTL_START, 1);
        Ok(())
    }
    /// True once when the picture is complete in memory.
    pub fn poll(&mut self, h: &(impl Barrier + Diag)) -> Result<bool> {
        if self.state != Stage::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        if read(&self.m, INTR_STATUS)? & DONE == 0 {
            return Ok(false);
        }
        self.m.write(INTR_CLEAR, DONE);
        if !self.pending {
            return Ok(false);
        }
        let errors = self
            .path(Rect::from_size(1, 1))
            .and_then(|p| p.check(&self.m, &self.vbif, 1 << WRITER));
        self.fail(h, errors)?;
        h.fence(Fence::DmaRead);
        self.pending = false;
        Ok(true)
    }
    /// Compose one frame and wait for it.
    pub async fn write(
        &mut self,
        h: &impl Hal,
        frame: &Frame<'_>,
        target: &Target<'_>,
    ) -> Result<()> {
        self.submit(h, frame, target)?;
        let r = wait::until(h, Wait::Frame, self.cfg.timeouts.frame, || {
            match self.poll(h) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await;
        self.fail(h, r.unwrap_or_else(|e| Err(e.into())))
    }
    async fn drain(&self, h: &(impl Sleep + Diag)) -> Result<()> {
        let (m, t) = (&self.m, &self.cfg.timeouts);
        let path = self.path(Rect::from_size(1, 1))?;
        interrupts(m, INTR_EN, DONE, false)?;
        let clients = self.cfg.pipes.clients() | 1 << WRITER;
        bus::halt(h, &self.vbif, clients, t.halt).await?;
        path.reset(h, m, t).await?;
        let bits = path.clear(m);
        m.write(WB_MUX, 15);
        path.ctl(m).write(CTL_WB_FLUSH, WB2);
        path.trigger(m, bits | WRITEBACK);
        m.write(INTR_CLEAR, DONE);
        revision(m).map(|_| ())
    }
    /// Halt the bus clients until the next start. Buffers are free after
    /// this returns Ok. Otherwise keep them mapped and retry.
    pub async fn stop(&mut self, h: &impl Hal) -> Result<()> {
        if matches!(self.state, Stage::Attached | Stage::Stopped) {
            return Ok(());
        }
        revision(&self.m)?;
        enter(h, &mut self.state, Stage::Stopping);
        let r = self.drain(h).await;
        self.fail(h, r)?;
        h.fence(Fence::Full);
        self.pending = false;
        enter(h, &mut self.state, Stage::Stopped);
        Ok(())
    }
}
