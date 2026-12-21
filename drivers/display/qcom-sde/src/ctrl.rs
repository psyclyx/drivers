//! Display control, VBIF configuration and interrupt ownership.
use crate::{
    Error, Fault, Invalid, Result, Unsupported, Wait,
    color::{self, Histogram, Profile},
    compression,
    corner::Mask,
    mixer::Frame,
    read,
    regs::{
        CTL_DSC_ACTIVE, CTL_DSC_FLUSH, CTL_FETCH_PIPE_ACTIVE, CTL_FLUSH, CTL_INTF_ACTIVE,
        CTL_INTF_FLUSH, CTL_INTF_MASTER, CTL_PREPARE, CTL_START, CTL_SW_RESET, CTL_TOP,
        INTF_FRAME_COUNT, INTF_LINE_COUNT, INTF_MISR_CTRL, INTF_MISR_SIGNATURE, INTF_MUX,
        INTF_STATUS, INTF_TEAR_AUTOREFRESH_CONFIG, INTF_TEAR_INT_COUNT_VAL, INTF_TEAR_LINE_COUNT,
        INTF_TEAR_MDP_VSYNC_SEL, INTF_TEAR_SYNC_CONFIG_VSYNC, INTF_TEAR_TEAR_CHECK_EN,
        INTF_TIMING_ENGINE_EN, INTF_UNDERRUN_COUNT, INTR_CLEAR, INTR_EN, INTR_STATUS, LM_MISR_CTRL,
        LM_MISR_SIGNATURE, MDP_CLK_CTRL, MDSS_HW_VERSION, PP_DITHER, PP_DSC_MODE, SDE_HW_RC_REG1,
        SSPP_UBWC_ERROR_STATUS, TEAR_INTR_CLEAR, TEAR_INTR_EN, TEAR_INTR_STATUS, UBWC_STATIC,
        VBIF_OUT_AXI_AINNERSHARED, VBIF_OUT_AXI_AMEMTYPE_CONF0, VBIF_OUT_AXI_ASHARED,
        VBIF_XIN_CLR_ERR, VBIF_XIN_HALT_CTRL0, VBIF_XIN_HALT_CTRL1, VBIF_XIN_PND_ERR,
        VBIF_XIN_SRC_ERR, VBIF_XINL_QOS_LVL_REMAP_000, VBIF_XINL_QOS_RP_REMAP_000,
    },
    timing::{Dither, Tear, Timing},
    update,
};
use dsi::{Link, Traffic, handoff::Setup};
mod handoff;
mod session;
use crate::security::{Content, DENIED};
use hw::{
    Barrier, Bound, Diag, Fence, Field, Hal, Mmio, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use hw::{DmaBuffer, dma::memory::Unmapped};
use session::Direct;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Resources bound.
    Attached,
    /// Using a live firmware display.
    Handoff,
    /// Control path reset.
    Reset,
    /// Ready for the first frame.
    Ready,
    /// Timing or command engine running.
    Running,
    /// Drain in progress or interrupted. Retain all buffers and retry stop.
    Stopping,
    /// Sources drained.
    Stopped,
    /// Timeout or fault.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Handoff => Handoff,
        Reset => Reset,
        Ready => Configured,
        Running => Running,
        Stopping => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Control path wait limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// CTL self-clear.
    pub reset: Bound,
    /// Latch, completion and shutdown.
    pub frame: Bound,
    /// VBIF read drain.
    pub halt: Bound,
}

impl Timeouts {
    /// CTL reset and XIN drain bounds from sde_hw_ctl and sde_hw_catalog.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(2), us(20)),
        frame: Bound::new(ms(100), us(50)),
        halt: Bound::new(us(0x4000), us(501)),
    };
}
/// Controller configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Downstream interface timing and packet format.
    pub link: Link,
    /// Command mode tear signal.
    pub tear: Option<Tear>,
    /// Highest memory bank bit selector.
    pub bank: u8,
    /// Optional output precision reduction.
    pub dither: Option<Dither>,
    /// Bounded service waits.
    pub timeouts: Timeouts,
}

impl Config {
    /// No output dithering or tear checking. Set [Self::tear] for command mode.
    #[must_use]
    pub const fn new(link: Link, bank: u8) -> Self {
        Self {
            link,
            tear: None,
            bank,
            dither: None,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Compute the hardware timings and check auxiliary settings.
    pub fn validate(&self) -> Result<Timing> {
        if self.bank > 1
            || self
                .dither
                .is_some_and(|d| d.matrix.iter().any(|v| *v > 15))
            || [self.timeouts.reset, self.timeouts.frame, self.timeouts.halt]
                .iter()
                .any(|b| b.poll.is_zero() || b.limit.is_zero())
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        let timing = Timing::calculate(&self.link, self.tear)?;
        if let Some(c) = self.link.compression {
            compression::initial_lines(c)?;
        }
        Ok(timing)
    }
}
const DONE: u32 = 1 << 8;
const VSYNC: u32 = 1 << 27;
const UNDERRUN: u32 = 1 << 26;
const MAIN: u32 = DONE | VSYNC | UNDERRUN;
const TEAR: u32 = 0x1f;
/// Acknowledged display interrupt sources.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// MDP status owned by this path.
    pub main: u32,
    /// INTF1 tear status.
    pub tear: u32,
    /// CTL observed idle with this event.
    pub latched: bool,
    /// The DSPP0 V histogram is locked for the controller to read.
    pub histogram: bool,
}

impl Irq {
    /// Frame or command transfer boundary.
    #[must_use]
    pub const fn complete(self, command: bool) -> bool {
        self.latched && self.main & if command { DONE } else { VSYNC } != 0
    }
    /// External tear pulse.
    #[must_use]
    pub const fn pulse(self) -> bool {
        self.tear & 8 != 0
    }
    /// Interface ran out of input.
    #[must_use]
    pub const fn underrun(self) -> bool {
        self.main & UNDERRUN != 0
    }
}
/// Shareable hard interrupt endpoint.
#[derive(Clone)]
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot the event before acknowledging only owned bits.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let m = &self.0;
        let main = read(m, INTR_STATUS)? & MAIN;
        let tear = read(m, TEAR_INTR_STATUS)? & TEAR;
        let latched = read(m, CTL_FLUSH)? == 0 && read(m, CTL_START)? & 1 == 0;
        let histogram = Histogram::capture(m)?;
        if tear != 0 {
            m.write(TEAR_INTR_CLEAR, tear);
        }
        if main != 0 {
            m.write(INTR_CLEAR, main);
        }
        Ok(Irq {
            main,
            tear,
            latched,
            histogram,
        })
    }
}
/// Scanout counters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Position {
    /// Video frame number.
    pub frame: u32,
    /// Video or virtual tear scanline.
    pub line: u32,
    /// Command write pointer.
    pub write: u32,
    /// Underflow count.
    pub underruns: u32,
}

/// Output signature collection point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tap {
    /// Mixer before post-processing.
    Mixer,
    /// Interface after post-processing.
    Interface,
}
impl Tap {
    const fn regs(self) -> (hw::Reg<u32>, hw::Reg<u32>) {
        match self {
            Self::Mixer => (LM_MISR_CTRL, LM_MISR_SIGNATURE),
            Self::Interface => (INTF_MISR_CTRL, INTF_MISR_SIGNATURE),
        }
    }
}
/// One CTL, one mixer and one DSI interface. The two mappings need not be adjacent.
pub struct Controller<M, V = M, D = Unmapped> {
    m: M,
    vbif: V,
    cfg: Config,
    timing: Timing,
    state: State,
    pending: Option<Content>,
    current: Content,
    direct: Option<Direct<D>>,
    held: Option<u32>,
    histogram: Histogram,
}
impl<M: Mmio, V: Mmio> Controller<M, V> {
    /// Validate the intended mode without touching either register window.
    pub fn new(mdss: M, vbif: V, cfg: Config) -> Result<Self> {
        Self::bind(mdss, vbif, cfg, None)
    }
    /// Release both register mappings.
    #[must_use]
    pub fn into_registers(self) -> (M, V) {
        (self.m, self.vbif)
    }
}
impl<M: Mmio, V: Mmio, D: DmaBuffer> Controller<M, V, D> {
    fn bind(mdss: M, vbif: V, cfg: Config, direct: Option<Direct<D>>) -> Result<Self> {
        let timing = cfg.validate()?;
        Ok(Self {
            m: mdss,
            vbif,
            cfg,
            timing,
            state: State::Attached,
            pending: None,
            current: Content::Ordinary,
            direct,
            held: None,
            histogram: Histogram::Disabled,
        })
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// A frame is waiting for its first transfer boundary.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.pending.is_some()
    }
    /// Current interface programming.
    #[must_use]
    pub const fn timing(&self) -> Timing {
        self.timing
    }
    /// Interrupt access without a borrow of the controller.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.m.clone())
    }
    /// Check the silicon revision including the stepping.
    pub fn revision(&self) -> Result<u32> {
        let ver = read(&self.m, MDSS_HW_VERSION)?;
        if ver >> 16 != 0x6006 {
            return Err(Error::Unsupported(Unsupported::Revision(ver)));
        }
        Ok(ver)
    }
    /// Observe an active splash screen before [Self::adopt] or an orderly [Self::stop].
    /// The embedder retains the previous framebuffer until drain.
    pub fn handoff(&mut self, h: &impl Diag) -> Result<bool> {
        if self.state != State::Attached {
            return Err(Error::Invalid(Invalid::State));
        }
        self.revision()?;
        let live = read(&self.m, INTF_STATUS)? & 1 != 0
            || read(&self.m, INTF_TEAR_TEAR_CHECK_EN)? & 1 != 0;
        if live {
            enter(h, &mut self.state, State::Handoff);
        }
        Ok(live)
    }
    fn interrupts(&self, on: bool) -> Result<()> {
        let mask = if self.cfg.tear.is_some() {
            DONE | UNDERRUN
        } else {
            VSYNC | UNDERRUN
        };
        let main = if on { mask } else { 0 };
        let tear = if on && self.cfg.tear.is_some() {
            TEAR
        } else {
            0
        };
        update(&self.m, INTR_EN, MAIN, main)?;
        update(&self.m, TEAR_INTR_EN, TEAR, tear)?;
        if read(&self.m, INTR_EN)? & MAIN != main || read(&self.m, TEAR_INTR_EN)? & TEAR != tear {
            return Err(Error::Device(Fault::InterruptMask));
        }
        Ok(())
    }
    fn fail<T>(&mut self, h: &impl Diag, r: Result<T>) -> Result<T> {
        if r.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        r
    }
    /// Reset a quiescent control path. Use [Self::recover] after a fault.
    pub async fn reset(&mut self, h: &(impl Sleep + Diag)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped | State::Reset) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.revision()?;
        if read(&self.m, INTF_STATUS)? & 1 != 0 || read(&self.m, INTF_TEAR_TEAR_CHECK_EN)? & 1 != 0
        {
            return Err(Error::Invalid(Invalid::Busy));
        }
        self.interrupts(false)?;
        self.histogram.reset(&self.m, false)?;
        enter(h, &mut self.state, State::Reset);
        self.m.write(CTL_SW_RESET, 1);
        let result = wait::bit(
            h,
            Wait::Reset,
            &self.m,
            CTL_SW_RESET,
            Field::<u32>::bit(0),
            false,
            self.cfg.timeouts.reset,
        )
        .await
        .map(|_| ())
        .map_err(Into::into);
        self.fail(h, result)
    }
    fn bus(v: &Setup<&V>) -> Result<()> {
        v.update(VBIF_XIN_HALT_CTRL0, 3, 0)?;
        v.update(VBIF_OUT_AXI_AMEMTYPE_CONF0, 0x77, 0x33)?;
        v.update(VBIF_OUT_AXI_ASHARED, 3, 0)?;
        v.update(VBIF_OUT_AXI_AINNERSHARED, 3, 0)?;
        Self::remap(v, 0x77)?;
        v.transient(VBIF_XIN_CLR_ERR, 3);
        Ok(())
    }
    fn remap(v: &Setup<&V>, mask: u32) -> Result<()> {
        for (i, p) in [3u32, 3, 4, 4, 5, 5, 6, 6].into_iter().enumerate() {
            for r in [VBIF_XINL_QOS_RP_REMAP_000, VBIF_XINL_QOS_LVL_REMAP_000] {
                v.update(r.at(i, 8), mask, p * 0x11)?;
            }
        }
        Ok(())
    }
    fn display(&self, h: &impl Barrier, m: &Setup<&M>) -> Result<()> {
        let cmd = self.cfg.tear.is_some();
        let dsc = self.cfg.link.compression;
        m.write(UBWC_STATIC, 0x1e)?;
        m.write(CTL_TOP, 0xf000_0000 | (u32::from(cmd) << 17))?;
        m.write(CTL_INTF_ACTIVE, 2)?;
        m.write(CTL_INTF_MASTER, 0)?;
        m.write(CTL_DSC_ACTIVE, u32::from(dsc.is_some()))?;
        m.write(SDE_HW_RC_REG1, 0)?;
        if let Some(d) = self.cfg.dither {
            d.program(m, self.cfg.link.format)?;
        } else {
            m.set(PP_DITHER, 1, 0)?;
        }
        compression::program(m, dsc, !cmd)?;
        self.timing.program(m, h, &self.cfg.link, self.cfg.tear)
    }
    fn configure_inner(&self, h: &impl Barrier) -> Result<()> {
        let m = &self.m;
        let clocks = read(m, MDP_CLK_CTRL)?;
        m.write(MDP_CLK_CTRL, clocks | 0x101);
        let result = Self::bus(&Setup::Program(&self.vbif));
        m.write(MDP_CLK_CTRL, clocks);
        result?;
        self.display(h, &Setup::Program(m))?;
        if let Some(t) = self.cfg.tear {
            let sync = self.timing.divisor | (1 << 19) | (u32::from(t.external) << 20);
            if read(m, INTF_TEAR_TEAR_CHECK_EN)? & 1 == 0
                || read(m, INTF_TEAR_AUTOREFRESH_CONFIG)? >> 31 != 0
                || read(m, INTF_TEAR_MDP_VSYNC_SEL)? & 15 != u32::from(t.source)
                || read(m, INTF_TEAR_SYNC_CONFIG_VSYNC)? & 0x1f_ffff != sync
            {
                return Err(Error::Device(Fault::Trigger));
            }
        }
        m.write(INTR_CLEAR, MAIN);
        m.write(TEAR_INTR_CLEAR, TEAR);
        self.interrupts(true)
    }
    /// Set up the bus and interface with memory fetches still disabled.
    pub fn configure(&mut self, h: &(impl Barrier + Diag)) -> Result<()> {
        if self.state != State::Reset {
            return Err(Error::Invalid(Invalid::State));
        }
        if read(&self.m, CTL_SW_RESET)? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let r = self.configure_inner(h);
        self.fail(h, r)?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    fn available(&self) -> Result<()> {
        if !matches!(self.state, State::Ready | State::Running) {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.pending() || read(&self.m, CTL_FLUSH)? != 0 || read(&self.m, CTL_START)? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        Ok(())
    }
    /// Install a corner mask while quiescent. The first LM flush enables it.
    pub fn corners(&self, mask: Option<&Mask<'_>>) -> Result<()> {
        if self.state != State::Ready {
            return Err(Error::Invalid(Invalid::State));
        }
        if let Some(mask) = mask {
            mask.validate(self.timing.bounds)?;
            mask.program(&self.m);
        } else {
            self.m.write(SDE_HW_RC_REG1, 0);
        }
        Ok(())
    }
    /// Change video refresh without replacing the running data path.
    /// Coordinate the corresponding DSI host change before the next submit.
    pub fn mode_set(&mut self, h: &impl Barrier, link: Link) -> Result<()> {
        let old = self.cfg.link;
        if link.traffic == Traffic::Command
            || link.traffic != old.traffic
            || link.compression != old.compression
            || old.mode.hdisplay != link.mode.hdisplay
            || old.mode.vdisplay != link.mode.vdisplay
            || link.format != old.format
            || link.lanes != old.lanes
            || link.channel != old.channel
        {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        let cfg = Config { link, ..self.cfg };
        let t = cfg.validate()?;
        self.available()?;
        t.program(&Setup::Program(&self.m), h, &link, None)?;
        self.timing = t;
        self.cfg = cfg;
        Ok(())
    }
    /// Change the external tear connection at a command boundary.
    pub fn external_tear(&mut self, on: bool) -> Result<()> {
        self.available()?;
        let t = self
            .cfg
            .tear
            .as_mut()
            .ok_or(Error::Invalid(Invalid::Tear))?;
        update(
            &self.m,
            INTF_TEAR_SYNC_CONFIG_VSYNC,
            1 << 20,
            u32::from(on) << 20,
        )?;
        if read(&self.m, INTF_TEAR_SYNC_CONFIG_VSYNC)? & (1 << 20) != u32::from(on) << 20 {
            return Err(Error::Device(Fault::Trigger));
        }
        t.external = on;
        Ok(())
    }
    /// Repeat the programmed command frame every n pulses. Zero disables.
    /// Retain the source buffers while auto-refresh is active.
    pub fn autorefresh(&self, n: u8) -> Result<()> {
        if n != 0 && !self.attached() {
            return Err(DENIED);
        }
        self.available()?;
        if self.state != State::Running || self.cfg.tear.is_none() {
            return Err(Error::Invalid(Invalid::State));
        }
        self.repetition(n)
    }
    // linux: sde_hw_intf_get_autorefresh_config. The count has no
    // meaning while disabled. Never release buffers on a failed disable.
    fn repetition(&self, n: u8) -> Result<()> {
        let target = if n == 0 { 0 } else { 1 << 31 | u32::from(n) };
        self.m.write(INTF_TEAR_AUTOREFRESH_CONFIG, target);
        let mask = if n == 0 { 1 << 31 } else { 0x8000_ffff };
        if read(&self.m, INTF_TEAR_AUTOREFRESH_CONFIG)? & mask != target {
            return Err(Error::Device(Fault::Trigger));
        }
        Ok(())
    }
    /// Read live counters.
    pub fn position(&self) -> Result<Position> {
        let m = &self.m;
        Ok(Position {
            frame: read(m, INTF_FRAME_COUNT)?,
            line: read(
                m,
                if self.cfg.tear.is_some() {
                    INTF_TEAR_INT_COUNT_VAL
                } else {
                    INTF_LINE_COUNT
                },
            )? & 0xffff,
            write: read(m, INTF_TEAR_LINE_COUNT)? & 0xffff,
            underruns: read(m, INTF_UNDERRUN_COUNT)?,
        })
    }
    /// Check both client IDs and clear only their captured faults.
    pub fn check_bus(&self) -> Result<()> {
        self.bus_errors(true)
    }
    fn bus_errors(&self, acknowledge: bool) -> Result<()> {
        let v = &self.vbif;
        // linux: sde_kms_is_vbif_operation_allowed. XIN control is
        // reserved for trusted UI until the stream switch returns.
        let errors = if self.held.is_some() {
            0
        } else {
            (read(v, VBIF_XIN_PND_ERR)? | read(v, VBIF_XIN_SRC_ERR)?) & 3
        };
        if errors != 0 {
            if acknowledge {
                v.write(VBIF_XIN_CLR_ERR, errors);
            }
            return Err(Error::Device(Fault::Bus(errors)));
        }
        for i in 0..2 {
            let r = SSPP_UBWC_ERROR_STATUS.at(i, 0x20000);
            let status = read(&self.m, r)? & 0x7fff_ffff;
            if status != 0 {
                if acknowledge {
                    self.m.write(r, 1 << 31);
                }
                return Err(Error::Device(Fault::Compression(status)));
            }
        }
        Ok(())
    }
    /// Validate and publish one complete frame. Keep both old and new DMA
    /// buffers mapped until [Self::poll] or [Self::on_irq] reports completion.
    #[inline]
    pub fn submit(&mut self, h: &impl Barrier, frame: &Frame<'_>) -> Result<()> {
        self.submit_inner(h, frame, None, Content::Ordinary)
    }

    /// Publish a complete DSPP0 color profile together with a frame.
    ///
    /// Later [Self::submit] calls retain this profile until replacement
    /// or reset. The first frame defaults to bypass. Replacing a profile
    /// discards any unread histogram. Deliver all captured events first.
    #[inline]
    pub fn submit_color(
        &mut self,
        h: &impl Barrier,
        frame: &Frame<'_>,
        profile: &Profile<'_>,
    ) -> Result<()> {
        profile.validate()?;
        self.submit_inner(h, frame, Some(profile), Content::Ordinary)
    }

    fn submit_inner(
        &mut self,
        h: &impl Barrier,
        frame: &Frame<'_>,
        profile: Option<&Profile<'_>>,
        content: Content,
    ) -> Result<()> {
        frame.validate(self.timing.bounds)?;
        if (content == Content::Ordinary && !self.attached())
            || ((self.sensitive() || content.sensitive()) && profile.is_some_and(|p| p.histogram))
        {
            return Err(DENIED);
        }
        self.available()?;
        self.check_bus()?;
        let m = &self.m;
        let cmd = self.cfg.tear.is_some();
        if cmd && read(m, INTF_TEAR_AUTOREFRESH_CONFIG)? >> 31 != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        m.write(CTL_PREPARE, 1);
        let mut flush = content.program(self.current, h, m, frame)?;
        flush |= frame.program(
            &Setup::Program(m),
            self.timing.bounds,
            self.cfg.bank,
            self.timing.refresh > 60,
        )? | (1 << 31);
        m.write(CTL_INTF_FLUSH, 2);
        if self.cfg.link.compression.is_some() {
            m.write(CTL_DSC_FLUSH, 1);
            flush |= 1 << 22;
        }
        let bypass = Profile::default();
        if let Some(p) = profile.or_else(|| (self.state == State::Ready).then_some(&bypass)) {
            p.program(m);
            self.histogram.reset(m, p.histogram)?;
            flush |= color::FLUSH;
        }
        if content.sensitive() {
            if self.held.is_none() {
                self.misr(h, Tap::Mixer, 0);
                self.misr(h, Tap::Interface, 0);
            }
            if self.histogram != Histogram::Disabled {
                update(m, crate::regs::PA_OPMODE, 1 << 16, 0)?;
                self.histogram.reset(m, false)?;
                flush |= color::FLUSH;
            }
        }
        m.write(INTR_CLEAR, VSYNC | DONE);
        h.fence(Fence::DmaWrite);
        m.write(CTL_FLUSH, flush);
        self.pending = Some(content);
        if cmd {
            h.fence(Fence::Full);
            m.write(CTL_START, 1);
        } else if self.state == State::Ready {
            h.fence(Fence::Full);
            m.write(INTF_TIMING_ENGINE_EN, 1);
        }
        Ok(())
    }
    /// Apply a separately acknowledged event. Returns true once per frame.
    pub fn on_irq(&mut self, h: &(impl Barrier + Diag), irq: Irq) -> Result<bool> {
        // The IRQ owner may deliver a snapshot after shutdown has begun.
        // A stale frame must never release a buffer during the VBIF halt.
        if !matches!(self.state, State::Ready | State::Running) {
            return Ok(false);
        }
        if irq.histogram {
            self.histogram.event();
        }
        if irq.underrun() {
            return self.fail(h, Err(Error::Device(Fault::Underrun)));
        }
        if !self.pending() || !irq.complete(self.cfg.tear.is_some()) {
            return Ok(false);
        }
        let bus = self.check_bus();
        self.fail(h, bus)?;
        h.fence(Fence::DmaRead);
        self.current = self.pending.take().ok_or(Invalid::State)?;
        if self.state == State::Ready {
            enter(h, &mut self.state, State::Running);
        }
        Ok(true)
    }
    /// Service one interrupt snapshot without waiting.
    #[inline]
    pub fn poll(&mut self, h: &(impl Barrier + Diag)) -> Result<bool> {
        if !matches!(self.state, State::Ready | State::Running) {
            return Err(Error::Invalid(Invalid::State));
        }
        let irq = IrqHandle(&self.m).take_irq()?;
        self.on_irq(h, irq)
    }
    /// Finish a submitted transfer. Cancellation leaves [Self::pending] set.
    pub async fn finish(&mut self, h: &impl Hal) -> Result<()> {
        if !self.pending() || !matches!(self.state, State::Ready | State::Running) {
            return Err(Error::Invalid(Invalid::State));
        }
        let result = wait::until(h, Wait::Frame, self.cfg.timeouts.frame, || {
            match self.poll(h) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await;
        self.fail(h, result.unwrap_or_else(|e| Err(e.into())))
    }
    /// Submit a frame and wait for its first transfer boundary.
    pub async fn commit(&mut self, h: &impl Hal, frame: &Frame<'_>) -> Result<()> {
        self.submit(h, frame)?;
        self.finish(h).await
    }

    /// [Self::submit_color] followed by [Self::finish].
    pub async fn commit_color(
        &mut self,
        h: &impl Hal,
        frame: &Frame<'_>,
        profile: &Profile<'_>,
    ) -> Result<()> {
        self.submit_color(h, frame, profile)?;
        self.finish(h).await
    }

    /// Read one locked DSPP0 histogram and arm the next capture.
    ///
    /// Pass the interrupt to [Self::on_irq] or [Self::poll] first.
    /// Returns `false` without modifying the bins while collecting.
    /// Every count has 24 significant bits. A histogram belongs to the
    /// scan locked at interrupt service, which can follow a frame boundary.
    pub fn read_histogram(&mut self, bins: &mut [u32; 256]) -> Result<bool> {
        if !matches!(self.state, State::Ready | State::Running) {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.sensitive() {
            return Err(DENIED);
        }
        self.histogram.read(&self.m, bins)
    }
    /// Start a signature capture. Zero frames disables it. Requests
    /// during protected scanout leave the secure capture policy intact.
    pub fn signature(&self, h: &impl Barrier, tap: Tap, frames: u8) {
        if !self.sensitive() {
            self.misr(h, tap, frames);
        }
    }
    fn misr(&self, h: &impl Barrier, tap: Tap, frames: u8) {
        let (ctrl, _) = tap.regs();
        self.m.write(ctrl, 1 << 10);
        h.fence(Fence::Full);
        if frames != 0 {
            self.m.write(ctrl, (1 << 31) | (1 << 8) | u32::from(frames));
        } else {
            self.m.write(ctrl, 0);
        }
    }
    /// Read one hardware signature. All bit patterns are valid CRC values.
    pub async fn crc(&self, h: &(impl Sleep + Diag), tap: Tap) -> Result<u32> {
        if self.sensitive() {
            return Err(DENIED);
        }
        let (ctrl, data) = tap.regs();
        wait::bit(
            h,
            Wait::Crc,
            &self.m,
            ctrl,
            Field::<u32>::bit(9),
            true,
            self.cfg.timeouts.frame,
        )
        .await?;
        Ok(self.m.read(data))
    }
    async fn drain(&self, h: &(impl Sleep + Diag)) -> Result<()> {
        let m = &self.m;
        self.interrupts(false)?;
        self.repetition(0)?;
        m.write(INTF_TEAR_TEAR_CHECK_EN, 0);
        if read(m, INTF_TEAR_TEAR_CHECK_EN)? & 1 != 0 {
            return Err(Error::Device(Fault::Trigger));
        }
        m.write(INTF_TIMING_ENGINE_EN, 0);
        wait::bit(
            h,
            Wait::Drain,
            m,
            INTF_STATUS,
            Field::<u32>::bit(0),
            false,
            self.cfg.timeouts.frame,
        )
        .await?;
        update(&self.vbif, VBIF_XIN_HALT_CTRL0, 3, 3)?;
        wait::until(h, Wait::Halt, self.cfg.timeouts.halt, || {
            match read(&self.vbif, VBIF_XIN_HALT_CTRL1) {
                Ok(v) if v & 0x30000 != 0x30000 => None,
                Ok(_) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await??;
        m.write(CTL_FETCH_PIPE_ACTIVE, 0);
        if self.sensitive() {
            for i in 0..2 {
                update(
                    m,
                    crate::regs::SSPP_SRC_ADDR_SW_STATUS.at(i, 0x20000),
                    15,
                    0,
                )?;
            }
        }
        m.write(CTL_INTF_ACTIVE, 0);
        m.write(CTL_DSC_ACTIVE, 0);
        m.write(INTF_MUX, 0xf000f);
        m.write(PP_DSC_MODE, 0);
        self.revision()?;
        Ok(())
    }
    /// Hold both bus clients halted until the next configuration. After
    /// cancellation keep all mappings and retry. The full fence precedes
    /// release of a pending or displayed buffer.
    pub async fn stop(&mut self, h: &impl Hal) -> Result<()> {
        if !self.attached() {
            return Err(DENIED);
        }
        if self.state == State::Stopped {
            return Ok(());
        }
        self.revision()?;
        enter(h, &mut self.state, State::Stopping);
        let masked = self.histogram.reset(&self.m, false);
        self.fail(h, masked)?;
        let r = self.drain(h).await;
        self.fail(h, r)?;
        h.fence(Fence::Full);
        self.pending = None;
        self.current = Content::Ordinary;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Drain, reset and restore link configuration. Resubmit the desired frame.
    pub async fn recover(&mut self, h: &impl Hal) -> Result<()> {
        self.stop(h).await?;
        self.reset(h).await?;
        self.configure(h)
    }
}
