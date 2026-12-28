//! Control path, bus interface and interrupt ownership.
use crate::{
    Error, Fault, Invalid, Result, Unsupported, Wait, compression,
    mixer::{Frame, MAX_STAGE, VACANT},
    pipe::{Pipes, fetching},
    read,
    regs::{
        CTL_CDM_ACTIVE, CTL_CWB_ACTIVE, CTL_DSC_FLUSH, CTL_FETCH_PIPE_ACTIVE, CTL_FLUSH,
        CTL_INTF_ACTIVE, CTL_INTF_FLUSH, CTL_INTF_MASTER, CTL_LAYER_ACTIVE, CTL_MERGE_3D_ACTIVE,
        CTL_PIPE_ACTIVE, CTL_PREPARE, CTL_START, CTL_SW_RESET, CTL_TOP, CTL_WB_ACTIVE,
        INTF_FRAME_COUNT, INTF_LINE_COUNT, INTF_MUX, INTF_TEAR_AUTOREFRESH_CONFIG,
        INTF_TEAR_INT_COUNT_VAL, INTF_TEAR_LINE_COUNT, INTF_TEAR_SYNC_CONFIG_VSYNC,
        INTF_TEAR_TEAR_CHECK_EN, INTF_UNDERRUN_COUNT, INTR_CLEAR, INTR_EN, INTR_STATUS,
        INTR2_CLEAR, INTR2_EN, INTR2_STATUS, LM_BLEND0_FG_SRC_SEL, LM_BLEND0_OP,
        LM1_BLEND0_FG_SRC_SEL, LM1_BLEND0_OP, MDSS_HW_VERSION, MIXER, PIPE, PP_DITHER,
        PPB_FIFO_SIZE_CFG, PPB_SIZE_OVERLAP, SSPP_CLK_CTRL, SSPP_UBWC_ERROR_STATUS, STAGE,
        TEAR_INTR_CLEAR, TEAR_INTR_EN, TEAR_INTR_STATUS, UBWC_CTRL_2, UBWC_DEC_HW_VERSION,
        UBWC_PREDICTION_MODE, UBWC_STATIC, VBIF_IN_RD_LIM_CONF0, VBIF_OUT_AXI_AINNERSHARED,
        VBIF_OUT_AXI_AMEMTYPE_CONF0, VBIF_OUT_AXI_ASHARED, VBIF_XIN_CLR_ERR, VBIF_XIN_HALT_CTRL0,
        VBIF_XIN_HALT_CTRL1, VBIF_XIN_PND_ERR, VBIF_XIN_SRC_ERR, VBIF_XINL_QOS_LVL_REMAP,
        VBIF_XINL_QOS_RP_REMAP,
    },
    tear::{self, EXTERNAL, Tear, Timing},
    update,
};
use dsi::Link;
use hw::{
    Barrier, Bound, Diag, Fence, Field, Hal, Mmio, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Resources bound.
    Attached,
    /// The firmware display is live.
    Handoff,
    /// Control path reset.
    Reset,
    /// Ready for the first frame.
    Ready,
    /// At least one frame reached the panel.
    Running,
    /// Drain in progress or interrupted. Retain all buffers and retry stop.
    Stopping,
    /// No fetch outstanding.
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

/// Wait limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// CTL self-clear.
    pub reset: Bound,
    /// Frame completion.
    pub frame: Bound,
    /// Bus client drain.
    pub halt: Bound,
}
impl Timeouts {
    /// linux: SDE_REG_RESET_TIMEOUT_US, KICKOFF_TIMEOUT_MS and
    /// DEFAULT_VBIF_XIN_HALT_TIMEOUT.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(2), us(20)),
        frame: Bound::new(ms(84), us(50)),
        halt: Bound::new(us(0x4000), us(501)),
    };
}

/// Controller configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Compressed command-mode link, shared with the DSI host.
    pub link: Link,
    /// Transfer pacing.
    pub tear: Tear,
    /// Highest memory bank bit selector, 3 for DDR type 8 and 2 for type 7.
    /// linux: qcom,sde-highest-bank-bit.
    pub bank: u8,
    /// Pipes this controller may use.
    pub pipes: Pipes,
    /// Bounded service waits.
    pub timeouts: Timeouts,
}
impl Config {
    /// All DMA pipes and the panel's tear signal.
    #[must_use]
    pub const fn new(link: Link, bank: u8) -> Self {
        Self {
            link,
            tear: Tear::PANEL,
            bank,
            pipes: Pipes::ALL,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Compute the pacing and check every other setting.
    pub fn validate(&self) -> Result<Timing> {
        let t = self.timeouts;
        if !matches!(self.bank, 2 | 3)
            || self.pipes == Pipes::NONE
            || [t.reset, t.frame, t.halt]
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

/// CTL0 completion in the second status word.
const DONE: u32 = 1;
/// INTF1 underrun in the first status word.
const UNDERRUN: u32 = 1 << 26;
/// Auto-refresh, write and read pointer, tear pulse, tear, pulse end.
const TEAR: u32 = 0x5f;

/// Acknowledged interrupt sources.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// The control path finished a transfer.
    pub done: bool,
    /// The interface ran out of input.
    pub underrun: bool,
    /// INTF1 tear status.
    pub tear: u32,
    /// The control path was idle at this event.
    pub idle: bool,
}
impl Irq {
    /// End of a transfer whose configuration was consumed.
    #[must_use]
    pub const fn complete(self) -> bool {
        self.done && self.idle
    }
    /// Pulse of the panel.
    #[must_use]
    pub const fn pulse(self) -> bool {
        self.tear & 8 != 0
    }
    /// The panel overtook the transfer.
    #[must_use]
    pub const fn torn(self) -> bool {
        self.tear & 16 != 0
    }
}
/// Shareable hard interrupt endpoint.
#[derive(Clone)]
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Read the event before acknowledging owned bits only.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let m = &self.0;
        let done = read(m, INTR2_STATUS)? & DONE;
        let main = read(m, INTR_STATUS)? & UNDERRUN;
        let tear = read(m, TEAR_INTR_STATUS)? & TEAR;
        let idle = read(m, CTL_FLUSH)? == 0 && read(m, CTL_START)? & 1 == 0;
        for (r, v) in [
            (TEAR_INTR_CLEAR, tear),
            (INTR_CLEAR, main),
            (INTR2_CLEAR, done),
        ] {
            if v != 0 {
                m.write(r, v);
            }
        }
        Ok(Irq {
            done: done != 0,
            underrun: main != 0,
            tear,
            idle,
        })
    }
}

/// Transfer counters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Position {
    /// Frames sent.
    pub frame: u32,
    /// Line the panel is reading.
    pub line: u32,
    /// Lines written to the panel.
    pub write: u32,
    /// Underflow count.
    pub underruns: u32,
}

/// CTL0 with two mixers, two encoders and the first DSI interface.
pub struct Controller<M, V = M> {
    m: M,
    vbif: V,
    cfg: Config,
    timing: Timing,
    state: State,
    pending: bool,
}
impl<M: Mmio, V: Mmio> Controller<M, V> {
    /// Check the configuration without touching either window.
    pub fn new(mdss: M, vbif: V, cfg: Config) -> Result<Self> {
        let timing = cfg.validate()?;
        Ok(Self {
            m: mdss,
            vbif,
            cfg,
            timing,
            state: State::Attached,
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
    pub const fn state(&self) -> State {
        self.state
    }
    /// A frame has not completed yet.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.pending
    }
    /// Current dimensions and pacing.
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
    /// Check for revision 13.0, any stepping.
    pub fn revision(&self) -> Result<u32> {
        let v = read(&self.m, MDSS_HW_VERSION)?;
        if v >> 16 != 0xd000 {
            return Err(Error::Unsupported(Unsupported::Revision(v)));
        }
        Ok(v)
    }
    fn live(&self) -> Result<bool> {
        Ok(read(&self.m, INTF_TEAR_TEAR_CHECK_EN)? & 1 != 0)
    }
    /// Detect the bootloader's display. Follow with [Self::stop], and keep
    /// its framebuffer reserved until that returns.
    pub fn handoff(&mut self, h: &impl Diag) -> Result<bool> {
        if self.state != State::Attached {
            return Err(Error::Invalid(Invalid::State));
        }
        self.revision()?;
        let live = self.live()?;
        if live {
            enter(h, &mut self.state, State::Handoff);
        }
        Ok(live)
    }
    fn interrupts(&self, on: bool) -> Result<()> {
        let m = &self.m;
        for (r, mask) in [(INTR2_EN, DONE), (INTR_EN, UNDERRUN), (TEAR_INTR_EN, TEAR)] {
            let bits = if on { mask } else { 0 };
            update(m, r, mask, bits)?;
            if read(m, r)? & mask != bits {
                return Err(Error::Device(Fault::InterruptMask));
            }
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
        if self.live()? {
            return Err(Error::Invalid(Invalid::Busy));
        }
        self.interrupts(false)?;
        enter(h, &mut self.state, State::Reset);
        self.m.write(CTL_SW_RESET, 1);
        let r = wait::bit(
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
        self.fail(h, r)
    }
    async fn halt(&self, h: &(impl Sleep + Diag), clients: u32) -> Result<()> {
        update(&self.vbif, VBIF_XIN_HALT_CTRL0, clients, clients)?;
        let mask = clients << 16;
        wait::until(h, Wait::Halt, self.cfg.timeouts.halt, || {
            match read(&self.vbif, VBIF_XIN_HALT_CTRL1) {
                Ok(v) if v & mask != mask => None,
                Ok(_) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    fn clocks(&self, on: bool) -> Result<()> {
        for p in self.cfg.pipes.iter() {
            update(
                &self.m,
                SSPP_CLK_CTRL.at(p as usize, PIPE),
                1,
                u32::from(on),
            )?;
        }
        Ok(())
    }
    /// linux: sde_vbif_init_memtypes, sde_vbif_set_ot_limit and
    /// sde_vbif_set_qos_remap. A new read limit needs halted clients.
    async fn bus(&self, h: &(impl Sleep + Diag)) -> Result<()> {
        let v = &self.vbif;
        let clients = self.cfg.pipes.clients();
        for p in self.cfg.pipes.iter() {
            let xin = p.client();
            let (word, shift) = ((xin / 8) as usize, (xin % 8) * 4);
            update(
                v,
                VBIF_OUT_AXI_AMEMTYPE_CONF0.at(word, 4),
                7 << shift,
                3 << shift,
            )?;
            // linux: qcom,sde-vbif-qos-rt-remap.
            for (level, priority) in [4u32, 4, 5, 5, 5, 5, 5, 6].into_iter().enumerate() {
                for r in [VBIF_XINL_QOS_RP_REMAP, VBIF_XINL_QOS_LVL_REMAP] {
                    update(v, r.at(level * 2 + word, 4), 7 << shift, priority << shift)?;
                }
            }
            let shift = (xin % 4) * 8;
            update(
                v,
                VBIF_IN_RD_LIM_CONF0.at((xin / 4) as usize, 4),
                0xff << shift,
                0x28 << shift,
            )?;
        }
        update(v, VBIF_OUT_AXI_ASHARED, clients, 0)?;
        update(v, VBIF_OUT_AXI_AINNERSHARED, clients, 0)?;
        self.halt(h, clients).await?;
        v.write(VBIF_XIN_CLR_ERR, clients);
        update(v, VBIF_XIN_HALT_CTRL0, clients, 0)
    }
    /// linux: sde_hw_setup_ubwc_static, sde_encoder_helper_split_config
    /// and sde_hw_ctl_intf_cfg_v1.
    fn display(&self, h: &impl Barrier) -> Result<()> {
        let m = &self.m;
        // Swizzle levels two and three, static bank spread and macro tiles.
        m.write(
            UBWC_STATIC,
            6 | (1 << 3) | (u32::from(self.cfg.bank) << 4) | (1 << 12),
        );
        if read(m, UBWC_DEC_HW_VERSION)? >> 28 == 6 {
            m.write(UBWC_CTRL_2, 5);
            m.write(UBWC_PREDICTION_MODE, 1);
        }
        m.write(CTL_TOP, 0xf000_0000 | (1 << 17));
        for r in [
            CTL_WB_ACTIVE,
            CTL_CWB_ACTIVE,
            CTL_CDM_ACTIVE,
            CTL_MERGE_3D_ACTIVE,
        ] {
            m.write(r, 0);
        }
        m.write(CTL_INTF_ACTIVE, 2);
        m.write(CTL_INTF_MASTER, 2);
        // Two lines of latency buffer for one mixer, in groups of four.
        let fifo = self.timing.bounds.width() / 2;
        for i in 0..2 {
            m.write(PPB_FIFO_SIZE_CFG.at(i, MIXER), fifo & 0xfff);
            m.write(PPB_SIZE_OVERLAP.at(i, MIXER), 0);
            m.write(PP_DITHER.at(i, MIXER), 0);
        }
        if let Some(c) = self.cfg.link.compression {
            compression::program(m, c)?;
        }
        self.timing.program(m, h, self.cfg.tear)?;
        m.write(INTR2_CLEAR, DONE);
        m.write(INTR_CLEAR, UNDERRUN);
        m.write(TEAR_INTR_CLEAR, TEAR);
        self.interrupts(true)
    }
    /// Set up the bus, encoders and interface. Nothing is fetched yet.
    /// Repeat [Self::reset] and this after a cancellation.
    pub async fn configure(&mut self, h: &(impl Barrier + Sleep + Diag)) -> Result<()> {
        if self.state != State::Reset {
            return Err(Error::Invalid(Invalid::State));
        }
        if read(&self.m, CTL_SW_RESET)? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let r = async {
            self.clocks(true)?;
            self.bus(h).await?;
            self.clocks(false)?;
            self.display(h)
        }
        .await;
        self.fail(h, r)?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    fn available(&self) -> Result<()> {
        if !matches!(self.state, State::Ready | State::Running) {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.pending || read(&self.m, CTL_FLUSH)? != 0 || read(&self.m, CTL_START)? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        Ok(())
    }
    fn connect(&self, on: bool) -> Result<()> {
        let bits = if on { EXTERNAL } else { 0 };
        update(&self.m, INTF_TEAR_SYNC_CONFIG_VSYNC, EXTERNAL, bits)?;
        if read(&self.m, INTF_TEAR_SYNC_CONFIG_VSYNC)? & EXTERNAL != bits {
            return Err(Error::Device(Fault::Trigger));
        }
        Ok(())
    }
    /// Follow the panel's signal or the internal counter from now on.
    /// Before the first frame only the wish is stored.
    pub fn external_tear(&mut self, on: bool) -> Result<()> {
        self.available()?;
        if self.state == State::Running {
            self.connect(on)?;
        }
        self.cfg.tear.external = on;
        Ok(())
    }
    /// Change the panel refresh rate between two frames. Switch the panel
    /// and the DSI clock in the same gap. Only blanking and clock may
    /// differ. linux: sde_encoder_phys_cmd_mode_set with a timing switch.
    pub fn retime(&mut self, h: &(impl Barrier + Diag), link: Link) -> Result<()> {
        let old = self.cfg.link;
        if (Link {
            mode: old.mode,
            ..link
        }) != old
            || (link.mode.hdisplay, link.mode.vdisplay) != (old.mode.hdisplay, old.mode.vdisplay)
        {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        let cfg = Config { link, ..self.cfg };
        let timing = cfg.validate()?;
        self.available()?;
        if self.repeating()? {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let r = timing.program(&self.m, h, cfg.tear).and_then(|()| {
            if self.state == State::Running && cfg.tear.external {
                self.connect(true)?;
            }
            Ok(())
        });
        self.fail(h, r)?;
        self.cfg = cfg;
        self.timing = timing;
        Ok(())
    }
    fn repeating(&self) -> Result<bool> {
        Ok(read(&self.m, INTF_TEAR_AUTOREFRESH_CONFIG)? >> 31 != 0)
    }
    /// Repeat the last frame every n tear pulses. Zero disables. Keep its
    /// buffers mapped while this is active.
    /// linux: sde_hw_intf_setup_autorefresh_config.
    pub fn autorefresh(&self, n: u8) -> Result<()> {
        self.available()?;
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let (target, mask) = if n == 0 {
            (0, 1 << 31)
        } else {
            (1 << 31 | u32::from(n), 0x8000_ffff)
        };
        self.m.write(INTF_TEAR_AUTOREFRESH_CONFIG, target);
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
            line: read(m, INTF_TEAR_INT_COUNT_VAL)? & 0xffff,
            write: read(m, INTF_TEAR_LINE_COUNT)? & 0xffff,
            underruns: read(m, INTF_UNDERRUN_COUNT)?,
        })
    }
    /// Report and clear errors of the owned bus clients and decoders.
    pub fn check_bus(&self) -> Result<()> {
        let v = &self.vbif;
        let errors =
            (read(v, VBIF_XIN_PND_ERR)? | read(v, VBIF_XIN_SRC_ERR)?) & self.cfg.pipes.clients();
        if errors != 0 {
            v.write(VBIF_XIN_CLR_ERR, errors);
            return Err(Error::Device(Fault::Bus(errors)));
        }
        for p in self.cfg.pipes.iter() {
            let r = SSPP_UBWC_ERROR_STATUS.at(p as usize, PIPE);
            let status = read(&self.m, r)? & 0x7fff_ffff;
            if status != 0 {
                self.m.write(r, 1 << 31);
                return Err(Error::Device(Fault::Compression(status)));
            }
        }
        Ok(())
    }
    /// Publish one complete frame. The transfer starts at the next tear
    /// window. Keep the old and the new buffers mapped until [Self::poll]
    /// or [Self::on_irq] reports completion.
    /// linux: sde_encoder_kickoff, sde_hw_ctl_trigger_{pending,flush,start}.
    #[inline]
    pub fn submit(&mut self, h: &impl Barrier, frame: &Frame<'_>) -> Result<()> {
        frame.validate(self.timing.bounds, self.cfg.pipes)?;
        self.available()?;
        self.check_bus()?;
        let m = &self.m;
        if self.repeating()? {
            return Err(Error::Invalid(Invalid::Busy));
        }
        m.write(CTL_PREPARE, 1);
        let flush = frame.program(m, self.timing.bounds)?;
        m.write(CTL_INTF_FLUSH, 2);
        m.write(CTL_DSC_FLUSH, 3);
        m.write(INTR2_CLEAR, DONE);
        h.fence(Fence::DmaWrite);
        m.write(CTL_FLUSH, flush | (1 << 22) | (1 << 31));
        self.pending = true;
        h.fence(Fence::Full);
        m.write(CTL_START, 1);
        if self.state == State::Ready && self.cfg.tear.external {
            self.connect(true)?;
        }
        Ok(())
    }
    /// Apply a separately acknowledged event. True once per frame.
    pub fn on_irq(&mut self, h: &(impl Barrier + Diag), irq: Irq) -> Result<bool> {
        // A snapshot can arrive after shutdown has begun. It must not
        // release a buffer during the drain.
        if !matches!(self.state, State::Ready | State::Running) {
            return Ok(false);
        }
        if irq.underrun {
            return self.fail(h, Err(Error::Device(Fault::Underrun)));
        }
        if !self.pending || !irq.complete() {
            return Ok(false);
        }
        let bus = self.check_bus();
        self.fail(h, bus)?;
        h.fence(Fence::DmaRead);
        self.pending = false;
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
    /// Wait for a submitted transfer. Cancellation leaves [Self::pending] set.
    pub async fn finish(&mut self, h: &impl Hal) -> Result<()> {
        if !self.pending || !matches!(self.state, State::Ready | State::Running) {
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
    /// Submit a frame and wait until the panel has it.
    pub async fn commit(&mut self, h: &impl Hal, frame: &Frame<'_>) -> Result<()> {
        self.submit(h, frame)?;
        self.finish(h).await
    }
    /// linux: sde_encoder_helper_phys_disable and sde_vbif_halt_xin_mask.
    async fn drain(&self, h: &(impl Sleep + Diag)) -> Result<()> {
        let m = &self.m;
        self.interrupts(false)?;
        tear::disable(m)?;
        // The bootloader may use pipes this controller does not own.
        let clients = self.cfg.pipes.clients() | fetching(read(m, CTL_FETCH_PIPE_ACTIVE)?);
        self.halt(h, clients).await?;
        for (op, source) in [
            (LM_BLEND0_OP, LM_BLEND0_FG_SRC_SEL),
            (LM1_BLEND0_OP, LM1_BLEND0_FG_SRC_SEL),
        ] {
            for i in 0..=usize::from(MAX_STAGE) {
                m.write(op.at(i, STAGE), 0);
                m.write(source.at(i, STAGE), VACANT);
            }
        }
        for r in [
            CTL_FETCH_PIPE_ACTIVE,
            CTL_PIPE_ACTIVE,
            CTL_LAYER_ACTIVE,
            CTL_INTF_ACTIVE,
            CTL_INTF_MASTER,
        ] {
            m.write(r, 0);
        }
        compression::disable(m);
        m.write(INTF_MUX, 0xf000f);
        // Restart the counter of written lines.
        m.write(INTF_LINE_COUNT, 1 << 31);
        m.write(INTF_LINE_COUNT, 0);
        self.revision().map(|_| ())
    }
    /// Stop pacing and halt the bus clients until the next configuration.
    /// Buffers are free after this returns Ok. After a cancellation or an
    /// error keep them mapped and retry.
    pub async fn stop(&mut self, h: &impl Hal) -> Result<()> {
        if self.state == State::Stopped {
            return Ok(());
        }
        self.revision()?;
        enter(h, &mut self.state, State::Stopping);
        let r = self.drain(h).await;
        self.fail(h, r)?;
        h.fence(Fence::Full);
        self.pending = false;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Drain, reset and configure again. Submit the desired frame next.
    pub async fn recover(&mut self, h: &impl Hal) -> Result<()> {
        self.stop(h).await?;
        self.reset(h).await?;
        self.configure(h).await
    }
}
