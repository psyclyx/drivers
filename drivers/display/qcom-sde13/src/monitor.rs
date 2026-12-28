//! External monitor on INTF0, the input of the first DisplayPort stream.
//! linux: sde_encoder_phys_vid.c and sde_hw_intf_setup_timing_engine.
use crate::{
    Error, Fault, Frame, Invalid, Pipes, Result, Timeouts, Unsupported, Wait,
    arbiter::{self, Flush},
    bus,
    path::{Path, interrupts, revision},
    pipe::Usage,
    read,
    regs::{
        CTL_FLUSH, CTL_INTF_FLUSH, INTF0_ACTIVE_DATA_HCTL, INTF0_ACTIVE_HCTL,
        INTF0_ACTIVE_V_END_F0, INTF0_ACTIVE_V_START_F0, INTF0_BORDER_COLOR, INTF0_CONFIG,
        INTF0_CONFIG2, INTF0_DISPLAY_DATA_HCTL, INTF0_DISPLAY_HCTL, INTF0_DISPLAY_V_END_F0,
        INTF0_DISPLAY_V_START_F0, INTF0_FRAME_COUNT, INTF0_FRAME_LINE_COUNT_EN, INTF0_HSYNC_CTL,
        INTF0_HSYNC_SKEW, INTF0_LINE_COUNT, INTF0_MUX, INTF0_PANEL_FORMAT, INTF0_POLARITY_CTL,
        INTF0_RSCC_PANIC_CTRL, INTF0_TIMING_ENGINE_EN, INTF0_UNDERFLOW_COLOR, INTF0_UNDERRUN_COUNT,
        INTF0_VSYNC_PERIOD_F0, INTF0_VSYNC_PULSE_WIDTH_F0, INTR_CLEAR, INTR_EN, INTR_STATUS, MIXER,
        PP_DITHER, PPB_FIFO_SIZE_CFG, PPB_SIZE_OVERLAP,
    },
    update,
};
use fb::Mode;
use hw::{Barrier, Diag, Fence, Hal, Mmio, Sleep, lifecycle::enter, wait};
use scanout::Rect;

const UNDERRUN: u32 = 1 << 24;
const VSYNC: u32 = 1 << 25;
const OWNED: u32 = UNDERRUN | VSYNC;
/// Interface update bit of CTL_FLUSH. linux: INTF_IDX.
const INTERFACE: u32 = 1 << 31;

/// Life of a path other than the panel's.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Stage {
    /// Resources bound.
    Attached,
    /// Setup in progress or interrupted. Stop before the next start.
    Starting,
    /// Frames are accepted.
    Running,
    /// Drain in progress or interrupted. Retain all buffers and retry stop.
    Stopping,
    /// No bus access outstanding.
    Stopped,
    /// Timeout or fault. Stop before the next start.
    Failed,
}
hw::staged! {
    Stage {
        Attached => Attached,
        Starting => Reset,
        Running => Running,
        Stopping => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// Monitor configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    /// Raster, the same as in the DisplayPort source.
    pub mode: Mode,
    /// Two pixels per clock. Must match the DisplayPort source.
    pub wide: bool,
    /// Highest memory bank bit selector, the same as in [`crate::Config`].
    pub bank: u8,
    /// Pipes of this path. The panel must not own them.
    pub pipes: Pipes,
    /// Bounded waits.
    pub timeouts: Timeouts,
}

/// Raster registers of the interface, in clocks and lines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Raster {
    /// Clocks per line above clocks of the sync pulse.
    pub hsync: u32,
    /// Clocks per frame.
    pub period: u32,
    /// Clocks of the vertical sync pulse.
    pub pulse: u32,
    /// Last above first active clock of a line.
    pub columns: u32,
    /// First active clock of a frame.
    pub start: u32,
    /// Last clock of the window that contains the active area.
    pub end: u32,
    /// Last active clock of a frame, counted in whole lines.
    pub last: u32,
    /// Negative sync pulses, bit 0 horizontal and bit 1 vertical.
    pub polarity: u32,
}
impl Raster {
    /// The active area is moved to the end of the line and the frame.
    /// linux: drm_mode_to_intf_timing_params and
    /// sde_hw_intf_setup_timing_engine for INTF_DP.
    pub fn calculate(mode: &Mode, wide: bool) -> Result<Self> {
        if !mode.valid_raster() {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let pixels = [
            mode.hdisplay,
            mode.hsync_end - mode.hsync_start,
            mode.htotal,
        ];
        if mode.interlace || wide && pixels.iter().any(|v| v % 2 != 0) {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        let [active, sync, total] = pixels.map(|v| u32::from(v) >> u32::from(wide));
        let lines = u32::from(mode.vtotal);
        let pulse = u32::from(mode.vsync_end - mode.vsync_start) * total;
        let first = total - active;
        let blank = lines - u32::from(mode.vdisplay);
        let start = blank * total + first;
        // Totals of 16 bits each cannot overflow a product of 32 bits.
        let period = lines * total;
        Ok(Self {
            hsync: total << 16 | sync,
            period,
            pulse,
            columns: (total - 1) << 16 | first,
            start,
            end: period - 1,
            last: (start - 1) + u32::from(mode.vdisplay) * total,
            polarity: u32::from(!mode.phsync) | u32::from(!mode.pvsync) << 1,
        })
    }
}

/// Acknowledged events of the monitor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Blank {
    /// Start of the vertical blanking interval.
    pub vsync: bool,
    /// The interface ran out of pixels.
    pub underrun: bool,
    /// The last submitted configuration is in use.
    pub latched: bool,
}
/// Shareable hard interrupt endpoint.
#[derive(Clone)]
pub struct MonitorIrq<M> {
    m: M,
    path: Path,
}
impl<M: Mmio> MonitorIrq<M> {
    /// Read the event before acknowledging owned bits only.
    pub fn take_irq(&self) -> Result<Blank> {
        take(&self.m, &self.path)
    }
}
fn take(m: &impl Mmio, path: &Path) -> Result<Blank> {
    let status = read(m, INTR_STATUS)? & OWNED;
    let latched = !path.busy(m)?;
    if status != 0 {
        m.write(INTR_CLEAR, status);
    }
    Ok(Blank {
        vsync: status & VSYNC != 0,
        underrun: status & UNDERRUN != 0,
        latched,
    })
}

/// CTL1 with LM2 and LM3, the second merger and INTF0.
pub struct Monitor<M, V = M> {
    m: M,
    vbif: V,
    cfg: Settings,
    path: Path,
    raster: Raster,
    state: Stage,
    pending: bool,
    // Set up ahead of the first frame, for votes in hardware.
    arranged: bool,
}
impl<M: Mmio, V: Mmio> Monitor<M, V> {
    /// Check the configuration without touching either window.
    pub fn new(mdss: M, vbif: V, cfg: Settings) -> Result<Self> {
        let raster = Raster::calculate(&cfg.mode, cfg.wide)?;
        if !cfg.timeouts.valid() || !matches!(cfg.bank, 2 | 3) {
            return Err(Error::Invalid(Invalid::Config));
        }
        let bounds = Rect::from_size(cfg.mode.hdisplay.into(), cfg.mode.vdisplay.into());
        // linux: sde_plane.c _sde_plane_set_qos_lut.
        let usage = if bounds.width() > bounds.height() {
            Usage::Landscape
        } else {
            Usage::Portrait
        };
        Ok(Self {
            path: Path::new(1, bounds, cfg.pipes, usage)?,
            m: mdss,
            vbif,
            cfg,
            raster,
            state: Stage::Attached,
            pending: false,
            arranged: false,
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
    /// The last frame is not on the wire yet, so the buffers of the frame
    /// before are still in use.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.pending
    }
    /// Interrupt access without a borrow of the controller.
    pub fn irq_handle(&self) -> MonitorIrq<M>
    where
        M: Clone,
    {
        MonitorIrq {
            m: self.m.clone(),
            path: self.path,
        }
    }
    fn fail<T>(&mut self, h: &impl Diag, r: Result<T>) -> Result<T> {
        if r.is_err() {
            enter(h, &mut self.state, Stage::Failed);
        }
        r
    }
    fn interface(&self) -> Result<()> {
        let (m, r) = (&self.m, &self.raster);
        for (reg, v) in [
            (INTF0_HSYNC_CTL, r.hsync),
            (INTF0_VSYNC_PERIOD_F0, r.period),
            (INTF0_VSYNC_PULSE_WIDTH_F0, r.pulse),
            (INTF0_DISPLAY_HCTL, r.columns),
            (INTF0_DISPLAY_V_START_F0, r.start),
            (INTF0_DISPLAY_V_END_F0, r.end),
            (INTF0_ACTIVE_HCTL, r.columns),
            (INTF0_ACTIVE_V_START_F0, r.start),
            (INTF0_ACTIVE_V_END_F0, r.last),
            (INTF0_BORDER_COLOR, 0),
            (INTF0_UNDERFLOW_COLOR, 0xff),
            (INTF0_HSYNC_SKEW, 0),
            (INTF0_POLARITY_CTL, r.polarity),
            (INTF0_FRAME_LINE_COUNT_EN, 3),
        ] {
            m.write(reg, v);
        }
        // Active window on both axes, no early fetch.
        update(m, INTF0_CONFIG, 7 << 29, 3 << 29)?;
        // Linux passes RGB888 for every depth.
        m.write(INTF0_PANEL_FORMAT, 0x213f);
        m.write(INTF0_DISPLAY_DATA_HCTL, r.columns);
        m.write(INTF0_ACTIVE_DATA_HCTL, 0);
        // Data window and refresh changes at a programmed line.
        m.write(INTF0_CONFIG2, 1 << 28 | 1 << 4 | u32::from(self.cfg.wide));
        update(m, INTF0_MUX, 15, self.path.buffer())
    }
    async fn prepare(&self, h: &(impl Barrier + Sleep + Diag)) -> Result<()> {
        let (m, p, t) = (&self.m, &self.path, &self.cfg.timeouts);
        interrupts(m, INTR_EN, OWNED, false)?;
        p.reset(h, m, t).await?;
        bus::clocks(m, p.pipes, true)?;
        bus::setup(h, &self.vbif, p.pipes, p.usage, false, t.halt).await?;
        bus::clocks(m, p.pipes, false)?;
        bus::layout(m, self.cfg.bank)?;
        let pair = p.pair(m);
        for i in 0..p.mixers {
            // Four lines of latency buffer, in groups of four pixels.
            let fifo = p.bounds.width() / p.mixers as u32;
            pair.write(PPB_FIFO_SIZE_CFG.at(i, MIXER), fifo & 0xfff);
            pair.write(PPB_SIZE_OVERLAP.at(i, MIXER), 0);
            pair.write(PP_DITHER.at(i, MIXER), 0);
        }
        self.interface()?;
        p.route(m, 1, 0);
        m.write(INTR_CLEAR, OWNED);
        interrupts(m, INTR_EN, OWNED, true)
    }
    fn publish(&mut self, h: &impl Barrier, frame: &Frame<'_>) -> Result<()> {
        let bits = self.path.compose(&self.m, frame)?;
        let ctl = self.path.ctl(&self.m);
        ctl.write(CTL_INTF_FLUSH, 1);
        self.pending = true;
        h.fence(Fence::Full);
        ctl.write(CTL_FLUSH, bits | INTERFACE);
        Ok(())
    }
    /// Set the path up ahead of [Self::start] when its votes change in
    /// hardware. Then hand over the first flush of the vote client, let
    /// the client settle and start.
    pub async fn arrange(&mut self, h: &(impl Barrier + Sleep + Diag)) -> Result<()> {
        self.idle()?;
        let level = arbiter::panic_level(&self.cfg.mode)?;
        enter(h, &mut self.state, Stage::Starting);
        let r = self.prepare(h).await;
        self.fail(h, r)?;
        arbiter::panic(&self.m, level);
        self.arranged = true;
        Ok(())
    }
    /// Hand the next frame, or a stopped path, to its vote client.
    /// linux: sde_hw_ctl_cesta_flush.
    pub async fn hand_over(&self, h: &(impl Sleep + Diag), flush: &Flush) -> Result<()> {
        let ready = match self.state {
            Stage::Starting => self.arranged,
            state => matches!(state, Stage::Running | Stage::Stopped),
        };
        if !ready {
            return Err(Error::Invalid(Invalid::State));
        }
        let path = &self.path;
        arbiter::hand_over(h, &self.m, &path.ctl(&self.m), path.index, flush).await
    }
    fn idle(&self) -> Result<()> {
        if !matches!(self.state, Stage::Attached | Stage::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        revision(&self.m)?;
        if read(&self.m, INTF0_TIMING_ENGINE_EN)? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        Ok(())
    }
    /// Start the raster with a first frame. The DisplayPort source must
    /// provide the pixel clock. Continue with [Self::finish].
    pub async fn start(
        &mut self,
        h: &(impl Barrier + Sleep + Diag),
        frame: &Frame<'_>,
    ) -> Result<()> {
        if !self.arranged {
            self.idle()?;
        }
        frame.validate(self.path.bounds, self.path.pipes)?;
        if !self.arranged {
            enter(h, &mut self.state, Stage::Starting);
            let r = self.prepare(h).await;
            self.fail(h, r)?;
        }
        self.arranged = false;
        let r = self.publish(h, frame);
        self.fail(h, r)?;
        h.fence(Fence::Full);
        self.m.write(INTF0_TIMING_ENGINE_EN, 1);
        enter(h, &mut self.state, Stage::Running);
        Ok(())
    }
    /// Replace the picture at the next vertical blank. Keep the old and the
    /// new buffers mapped until [Self::poll] or [Self::on_irq] returns true.
    #[inline]
    pub fn submit(&mut self, h: &impl Barrier, frame: &Frame<'_>) -> Result<()> {
        frame.validate(self.path.bounds, self.path.pipes)?;
        if self.state != Stage::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.pending || self.path.busy(&self.m)? {
            return Err(Error::Invalid(Invalid::Busy));
        }
        self.path.check(&self.m, &self.vbif, 0)?;
        self.publish(h, frame)
    }
    /// Apply a separately acknowledged event. True once per frame.
    pub fn on_irq(&mut self, h: &(impl Barrier + Diag), irq: Blank) -> Result<bool> {
        if self.state != Stage::Running {
            return Ok(false);
        }
        if irq.underrun {
            return self.fail(h, Err(Error::Device(Fault::Underrun)));
        }
        if !self.pending || !irq.vsync || !irq.latched {
            return Ok(false);
        }
        let bus = self.path.check(&self.m, &self.vbif, 0);
        self.fail(h, bus)?;
        h.fence(Fence::DmaRead);
        self.pending = false;
        Ok(true)
    }
    /// Service one interrupt snapshot without waiting.
    #[inline]
    pub fn poll(&mut self, h: &(impl Barrier + Diag)) -> Result<bool> {
        if self.state != Stage::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let irq = take(&self.m, &self.path)?;
        self.on_irq(h, irq)
    }
    /// Wait until the last frame is on the wire.
    pub async fn finish(&mut self, h: &impl Hal) -> Result<()> {
        if !self.pending || self.state != Stage::Running {
            return Err(Error::Invalid(Invalid::State));
        }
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
    /// Frames, current line and underruns.
    pub fn position(&self) -> Result<crate::Position> {
        let m = &self.m;
        let line = read(m, INTF0_LINE_COUNT)? & 0xffff;
        Ok(crate::Position {
            frame: read(m, INTF0_FRAME_COUNT)?,
            line,
            write: line,
            underruns: read(m, INTF0_UNDERRUN_COUNT)?,
        })
    }
    /// The engine finishes its frame.
    /// linux: sde_encoder_phys_vid_timing_engine_disable_wait.
    async fn quiet(&self, h: &(impl Sleep + Diag)) -> Result<()> {
        let m = &self.m;
        for _ in 0..2 {
            if read(m, INTF0_TIMING_ENGINE_EN)? & 1 == 0 {
                break;
            }
            m.write(INTR_CLEAR, VSYNC);
            m.write(INTF0_TIMING_ENGINE_EN, 0);
            let r = wait::until(h, Wait::Frame, self.cfg.timeouts.frame, || {
                match read(m, INTR_STATUS) {
                    Ok(v) if v & VSYNC == 0 => None,
                    r => Some(r.map(|_| ())),
                }
            })
            .await;
            // Without a pixel clock there is no last blank. The bus halt
            // that follows is what frees the buffers.
            match r {
                Ok(r) => r?,
                Err(e) => hw::ignore(h, Wait::Frame, Err::<(), Error>(e.into())),
            }
        }
        Ok(())
    }
    async fn drain(&self, h: &(impl Sleep + Diag)) -> Result<()> {
        let (m, p, t) = (&self.m, &self.path, &self.cfg.timeouts);
        interrupts(m, INTR_EN, OWNED, false)?;
        self.quiet(h).await?;
        bus::halt(h, &self.vbif, p.pipes.clients(), t.halt).await?;
        p.reset(h, m, t).await?;
        let bits = p.clear(m);
        m.write(INTF0_MUX, 0xf000f);
        m.write(INTF0_RSCC_PANIC_CTRL, 0);
        p.ctl(m).write(CTL_INTF_FLUSH, 1);
        p.trigger(m, bits | INTERFACE);
        m.write(INTR_CLEAR, OWNED);
        revision(m).map(|_| ())
    }
    /// Stop the raster and halt the bus clients until the next start. Call
    /// this before the DisplayPort source stops its pixel clock. Buffers are
    /// free after this returns Ok. Otherwise keep them mapped and retry.
    pub async fn stop(&mut self, h: &impl Hal) -> Result<()> {
        if matches!(self.state, Stage::Attached | Stage::Stopped) {
            return Ok(());
        }
        revision(&self.m)?;
        self.arranged = false;
        enter(h, &mut self.state, Stage::Stopping);
        let r = self.drain(h).await;
        self.fail(h, r)?;
        h.fence(Fence::Full);
        self.pending = false;
        enter(h, &mut self.state, Stage::Stopped);
        Ok(())
    }
}
