//! DECON resources, interrupt snapshots and lifecycle.
use crate::{
    Engine, Error, Fault, Fifo, Invalid, Output, Result, Timing, Trigger, Unsupported, Wait,
    Window, mixer, read,
    regs::{
        BLD_BG_IMG_SIZE_PRI, CLOCK_CON, CLOCK_CON_QACTIVE_PLL_ON, CON_WIN, DATA_PATH_CON_0,
        DATA_PATH_CON_1, DECON_INT_EN, DECON_INT_EN_EXTRA, DECON_INT_PEND, DECON_INT_PEND_EXTRA,
        DPIF_CRC_CON, DPIF_CRC_DATA_B, DPIF_CRC_DATA_G, DPIF_CRC_DATA_R, DPIF_SEL, DSIMIF_CRC_CON,
        DSIMIF_CRC_DATA_B, DSIMIF_CRC_DATA_G, DSIMIF_CRC_DATA_R, DSIMIF_SEL, EWR_CON, EWR_TIMER,
        FRAME_COUNT, GLOBAL_CON, GLOBAL_CON_DECON_EN, GLOBAL_CON_DECON_EN_F,
        GLOBAL_CON_OPERATION_MODE_CMD_F, GLOBAL_CON_RUN_STATUS, GLOBAL_CON_SRESET,
        GLOBAL_CON_TEN_BPC_MODE_F, HW_TRIG_EN, HW_TRIG_MASK_DECON, INT_PEND_DQE_DIMMING_END,
        INT_PEND_DQE_DIMMING_START, INT_PEND_EXTRA, INT_PEND_FRAME_DONE, INT_PEND_FRAME_START,
        INT_PEND_RESOURCE_CONFLICT, INT_PEND_TIME_OUT, OF_DTA_CONTROL, OF_DTA_THRESHOLD,
        OF_PIXEL_ORDER, OF_RD_URGENT_0, OF_RD_URGENT_1, OF_URGENT_EN, OF_WR_URGENT_0,
        PLL_SLEEP_CON, SHD_REG_UP_REQ, SHD_REG_UP_REQ_CMP, SHD_REG_UP_REQ_DQE,
        SHD_REG_UP_REQ_DQE_CGC, SHD_REG_UP_REQ_DQE_ROI, SHD_REG_UP_REQ_FOR_DECON,
        SHD_REG_UP_REQ_GLOBAL, SRAM_EN_OF_PRI_0, SRAM_EN_OF_SEC_0, SW_TRIG_DET_EN, SW_TRIG_EN,
        TRIG_CON, WIN_EN_F,
    },
    timing::wake_cycles,
    update,
};
use hw::{
    Barrier, Bound, Diag, Fence, Field, Hal, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use scanout::Rect;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Bound to the caller's resources.
    Attached,
    /// Inspecting firmware state.
    Handoff,
    /// Hardware reset.
    Reset,
    /// Configured with triggers masked.
    Ready,
    /// Display enabled.
    Running,
    /// Drain in progress or interrupted. Retain all buffers and retry stop.
    Stopping,
    /// No more frames.
    Stopped,
    /// Fault or timeout.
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
/// Polling bounds for reset, run, latch and stop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Software reset.
    pub reset: Bound,
    /// Run status.
    pub run: Bound,
    /// Frame start, shadow transfer or idle.
    pub frame: Bound,
    /// Per-frame and immediate stop.
    pub stop: Bound,
}

impl Timeouts {
    /// CAL reset and startup bounds and nominal 60 Hz stop.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(2), us(10)),
        run: Bound::new(ms(2), us(10)),
        frame: Bound::new(ms(100), us(20)),
        stop: Bound::new(ms(25), us(10)),
    };
    /// Allow at least one and a half display periods.
    #[must_use]
    pub fn for_refresh(hz: u32) -> Self {
        let span = us(1_500_000u64.div_ceil(u64::from(hz.max(1))));
        let t = Self::LINUX;
        Self {
            frame: t.frame.with_limit(t.frame.limit.max(span)),
            stop: t.stop.with_limit(span),
            ..t
        }
    }
}
/// Bus urgency watermarks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Thresholds {
    /// Deassertion level.
    pub low: u16,
    /// Assertion level.
    pub high: u16,
}

impl Thresholds {
    fn packed(self) -> u32 {
        (u32::from(self.high) << 16) | u32::from(self.low)
    }
}
/// Per-path memory urgency policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Urgent {
    /// Read urgency.
    pub read: Option<Thresholds>,
    /// Write urgency.
    pub write: Option<Thresholds>,
    /// Read wait cycles.
    pub wait: u16,
    /// Dynamic threshold adjustment.
    pub dynamic: Option<Thresholds>,
}

impl Urgent {
    /// Disable urgency signalling.
    pub const OFF: Self = Self {
        read: None,
        write: None,
        wait: 0,
        dynamic: None,
    };
    fn program(self, m: &impl Mmio) {
        m.write(
            OF_URGENT_EN,
            u32::from(self.read.is_some()) | (u32::from(self.write.is_some()) << 1),
        );
        m.write(OF_RD_URGENT_1, u32::from(self.wait));
        m.write(OF_DTA_CONTROL, u32::from(self.dynamic.is_some()));
        for (r, t) in [
            (OF_RD_URGENT_0, self.read),
            (OF_WR_URGENT_0, self.write),
            (OF_DTA_THRESHOLD, self.dynamic),
        ] {
            if let Some(t) = t {
                m.write(r, t.packed());
            }
        }
    }
}
/// Static resources and display mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Mixer instance.
    pub engine: Engine,
    /// Active mode.
    pub timing: Timing,
    /// Mask of mixer windows owned by this controller.
    pub windows: u16,
    /// Ten-bit input pipeline.
    pub ten_bit: bool,
    /// Route through DQE.
    pub quality: bool,
    /// Composite the round-corner mask.
    pub corner: bool,
    /// Simultaneous writeback using the auxiliary FIFO.
    pub capture: bool,
    /// Allow PLL sleep between command transfers.
    pub pll_sleep: bool,
    /// Early-wakeup margin before the following refresh.
    pub wake_lead_us: Option<u32>,
    /// Interconnect service thresholds.
    pub urgent: Urgent,
    /// Poll bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// Basic display path. Supply the assigned window mask explicitly.
    #[must_use]
    pub fn new(engine: Engine, timing: Timing, windows: u16) -> Self {
        Self {
            engine,
            timing,
            windows,
            ten_bit: timing.ten_bit,
            quality: false,
            corner: false,
            capture: false,
            pll_sleep: false,
            wake_lead_us: None,
            urgent: Urgent::OFF,
            timeouts: Timeouts::for_refresh(timing.refresh),
        }
    }
    /// Check capabilities and all tunables before touching registers.
    pub fn validate(&self) -> Result<()> {
        let t = self.timing;
        t.validate(self.engine)?;
        if (self.capture && (self.engine == Engine::Auxiliary || t.output == Output::Writeback))
            || (self.pll_sleep
                && (t.trigger == Trigger::Video || t.output.dual() || !t.output.dsi()))
            || (self.engine == Engine::Auxiliary && (self.quality || self.corner))
        {
            return Err(Error::Unsupported(Unsupported::Route));
        }
        let b = self.timeouts;
        if self.windows == 0
            || u32::from(self.windows) & !SHD_REG_UP_REQ_FOR_DECON != 0
            || self
                .wake_lead_us
                .is_some_and(|v| t.trigger == Trigger::Video || wake_cycles(t.refresh, v).is_none())
            || [b.reset, b.run, b.frame, b.stop]
                .iter()
                .any(|v| v.poll.is_zero())
            || [self.urgent.read, self.urgent.write, self.urgent.dynamic]
                .iter()
                .flatten()
                .any(|v| v.low > v.high)
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(())
    }
    fn enhancement(self) -> u32 {
        (u32::from(self.ten_bit && !self.timing.ten_bit) << 12)
            | (u32::from(self.quality) << 13)
            | (u32::from(self.corner) << 14)
    }
    fn global(self) -> u32 {
        SHD_REG_UP_REQ_GLOBAL
            | if self.engine == Engine::Auxiliary {
                0
            } else {
                SHD_REG_UP_REQ_CMP
            }
    }
}
/// Register regions. `clock` begins at the shared CLOCK_CON word.
#[derive(Clone, Debug)]
pub struct Registers<M> {
    /// Controller control/status.
    pub main: M,
    /// Plane blending and destination rectangles.
    pub win: M,
    /// Per-controller plane enable and mapping.
    pub wincon: M,
    /// Shared interface and DSC registers.
    pub sub: M,
    /// Shared clock control.
    pub clock: M,
}
/// Shadow groups to latch with a window update.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct QualityUpdate {
    /// Color processing parameters.
    pub pipeline: bool,
    /// Color gamut table.
    pub gamut: bool,
    /// Histogram region.
    pub region: bool,
}

impl QualityUpdate {
    fn bits(self) -> u32 {
        (u32::from(self.pipeline) * SHD_REG_UP_REQ_DQE)
            | (u32::from(self.gamut) * SHD_REG_UP_REQ_DQE_CGC)
            | (u32::from(self.region) * SHD_REG_UP_REQ_DQE_ROI)
    }
}
/// One atomic window set. All omitted owned windows are disabled.
#[derive(Clone, Copy, Debug)]
pub struct Frame<'a> {
    /// Placement in the local update rectangle.
    pub windows: &'a [Window],
    /// Panel update region or the full screen.
    pub region: Option<Rect>,
    /// Optional DQE shadow groups.
    pub quality: QualityUpdate,
}
impl<'a> Frame<'a> {
    /// Full refresh.
    #[must_use]
    pub fn new(windows: &'a [Window]) -> Self {
        Self {
            windows,
            region: None,
            quality: QualityUpdate::default(),
        }
    }
}
/// Acknowledged frame and error status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// DECON_INT_PEND.
    pub pending: u32,
    /// DECON_INT_PEND_EXTRA.
    pub extra: u32,
}

impl Irq {
    /// Frame accepted.
    #[must_use]
    pub const fn started(self) -> bool {
        self.pending & INT_PEND_FRAME_START != 0
    }
    /// Last line completed.
    #[must_use]
    pub const fn done(self) -> bool {
        self.pending & INT_PEND_FRAME_DONE != 0
    }
    fn check(self) -> Result<()> {
        if self.extra & INT_PEND_RESOURCE_CONFLICT != 0 {
            return Err(Error::Device(Fault::Conflict));
        }
        if self.extra & INT_PEND_TIME_OUT != 0 {
            return Err(Error::Device(Fault::Timeout));
        }
        Ok(())
    }
}
const EVENTS: u32 = INT_PEND_DQE_DIMMING_START
    | INT_PEND_DQE_DIMMING_END
    | INT_PEND_FRAME_START
    | INT_PEND_FRAME_DONE
    | INT_PEND_EXTRA;
const EXTRA: u32 = INT_PEND_RESOURCE_CONFLICT | INT_PEND_TIME_OUT;
/// Independent interrupt-side access.
#[derive(Clone, Debug)]
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot extended errors before acknowledging their parent.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let pending = read(&self.0, DECON_INT_PEND)? & EVENTS;
        let mut extra = 0;
        if pending & INT_PEND_EXTRA != 0 {
            extra = read(&self.0, DECON_INT_PEND_EXTRA)? & EXTRA;
            self.0.write(DECON_INT_PEND_EXTRA, extra);
        }
        if pending != 0 {
            self.0.write(DECON_INT_PEND, pending);
        }
        Ok(Irq { pending, extra })
    }
}
/// Successful stop method.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// Boundary drain.
    Frame,
    /// Escalation to direct stop.
    Immediate,
}

#[derive(Clone, Copy)]
struct Pending {
    mask: u32,
    trigger: bool,
}
/// Owner of one DECON mixer.
pub struct Controller<M> {
    regs: Registers<M>,
    cfg: Config,
    pps: Option<[u8; 128]>,
    state: State,
    pending: Option<Pending>,
    region: Option<Rect>,
}
/// Convert eight consecutive FIFO resource bits to nibble enables.
#[must_use]
pub const fn sram_word(bits: u8) -> u32 {
    let mut n = bits as u32;
    n = (n | (n << 12)) & 0x000f_000f;
    n = (n | (n << 6)) & 0x0303_0303;
    (n | (n << 3)) & 0x1111_1111
}
fn memory(m: &impl Mmio, r: Reg<u32>, mask: u64) {
    for i in 0..5 {
        m.write(r.at(i, 4), sram_word((mask >> (8 * i)) as u8));
    }
}
fn pps(t: Timing) -> Result<Option<[u8; 128]>> {
    t.compression
        .map(dsc::Config::pack)
        .transpose()
        .map_err(|_| Error::Invalid(Invalid::Compression))
}

impl<M: Mmio> Controller<M> {
    /// Validate the mode and retain its PPS without register access.
    pub fn new(regs: Registers<M>, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            regs,
            cfg,
            pps: pps(cfg.timing)?,
            state: State::Attached,
            pending: None,
            region: None,
        })
    }
    /// Current configuration.
    #[must_use]
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// A shadow transfer has yet to latch.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.pending.is_some()
    }
    /// Split interrupt view.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.regs.main.clone())
    }
    /// Return the register handles.
    #[must_use]
    pub fn into_registers(self) -> Registers<M> {
        self.regs
    }
    /// Hardware frame counter. All ones is a valid count.
    pub fn count(&self) -> Result<u32> {
        let count = self.regs.main.read(FRAME_COUNT);
        if count == u32::MAX {
            read(&self.regs.main, GLOBAL_CON)?;
        }
        Ok(count)
    }
    /// Read the current routing and mixer dimensions before handoff.
    /// Returns the mask of active owned windows. Stop before changing mode.
    pub fn adopt(&mut self, h: &impl Diag) -> Result<u16> {
        if self.state != State::Attached {
            return Err(Error::Invalid(Invalid::State));
        }
        let m = &self.regs.main;
        let control = read(m, GLOBAL_CON)?;
        let size = read(m, BLD_BG_IMG_SIZE_PRI)?;
        let routing = read(m, DATA_PATH_CON_0)?;
        let t = self.cfg.timing;
        if control & GLOBAL_CON_RUN_STATUS == 0
            || size != (u32::from(t.height) << 16 | u32::from(t.width))
            || (routing & 0xff) != (t.route() | (u32::from(self.cfg.capture) * 4))
        {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let mut enabled = 0;
        for i in 0..14 {
            if self.cfg.windows & (1 << i) != 0
                && read(&self.regs.wincon, CON_WIN.at(i, 0x1000))? & WIN_EN_F != 0
            {
                enabled |= 1 << i;
            }
        }
        enter(h, &mut self.state, State::Handoff);
        Ok(enabled)
    }
    fn interrupts(&self, enable: bool) -> Result<()> {
        let m = &self.regs.main;
        m.write(DECON_INT_PEND_EXTRA, EXTRA);
        m.write(DECON_INT_PEND, EVENTS);
        let mut mask = INT_PEND_FRAME_START | INT_PEND_FRAME_DONE | INT_PEND_EXTRA | 1;
        if self.cfg.engine == Engine::Primary {
            mask |= INT_PEND_DQE_DIMMING_START | INT_PEND_DQE_DIMMING_END;
        }
        let extra = if enable { EXTRA } else { 0 };
        let main = if enable { mask } else { 0 };
        m.write(DECON_INT_EN_EXTRA, extra);
        m.write(DECON_INT_EN, main);
        if read(m, DECON_INT_EN_EXTRA)? & EXTRA != extra || read(m, DECON_INT_EN)? & mask != main {
            return Err(Error::Device(Fault::InterruptMask));
        }
        Ok(())
    }
    /// Assert the self-clearing reset with display sources quiesced.
    pub async fn reset(&mut self, h: &(impl Sleep + Diag)) -> Result<()> {
        let m = &self.regs.main;
        update(m, GLOBAL_CON, GLOBAL_CON_SRESET, GLOBAL_CON_SRESET)?;
        enter(h, &mut self.state, State::Reset);
        self.pending = None;
        self.region = None;
        if let Err(e) = wait::bit(
            h,
            Wait::Reset,
            m,
            GLOBAL_CON,
            Field::<u32>::bit(28),
            false,
            self.cfg.timeouts.reset,
        )
        .await
        {
            enter(h, &mut self.state, State::Failed);
            return Err(e.into());
        }
        Ok(())
    }
    fn route(&self) -> Result<()> {
        let cfg = self.cfg;
        let t = cfg.timing;
        let sub = &self.regs.sub;
        let out = t.output;
        let n = out.channel();
        let id = cfg.engine as u32;
        let selector = id << 1;
        if out.dsi() {
            let other = DSIMIF_SEL.at(1 - n, 0x1000);
            if out.dual() {
                sub.write(other, 1);
            } else {
                // Release only a selector that still belongs to this DECON.
                let old = read(sub, other)? & 0xf;
                if old == selector || (id == 0 && old == 1) {
                    sub.write(other, 0xf);
                }
            }
            sub.write(DSIMIF_SEL.at(n, 0x1000), selector);
        } else if out.dp() {
            sub.write(DPIF_SEL.at(n, 0x1000), selector);
        }
        let m = &self.regs.main;
        let path = t.route() | cfg.enhancement() | if cfg.capture { 4 } else { 0 };
        update(m, DATA_PATH_CON_0, 0x70ff, path)?;
        if cfg.capture {
            update(m, DATA_PATH_CON_1, 0x33, 2 << 4)?;
        }
        update(
            m,
            OF_PIXEL_ORDER,
            7 << 4,
            if out.dsi() && t.compression.is_none() {
                4 << 4
            } else {
                0
            },
        )
    }
    fn program_mode(&self, t: Timing, fifo: &Fifo, table: Option<&[u8; 128]>) {
        let m = &self.regs.main;
        fifo.program(m, &self.regs.sub, self.cfg.engine, t, table);
        let cycles = self
            .cfg
            .wake_lead_us
            .and_then(|lead| wake_cycles(t.refresh, lead));
        if let Some(n) = cycles {
            m.write(EWR_TIMER, n);
        }
        m.write(EWR_CON, u32::from(cycles.is_some()));
    }
    /// Assign the FIFO banks and install the first mode with triggers held.
    pub fn configure(&mut self, h: &impl Diag) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Reset | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        let t = self.cfg.timing;
        let fifo = Fifo::calculate(self.cfg.engine, &t, t.bounds())?;
        let m = &self.regs.main;
        if read(m, GLOBAL_CON)? & (GLOBAL_CON_RUN_STATUS | GLOBAL_CON_SRESET) != 0 {
            return Err(Error::Invalid(Invalid::State));
        }
        update(
            &self.regs.clock,
            CLOCK_CON,
            0x1101_1111,
            if t.output.dp() {
                CLOCK_CON_QACTIVE_PLL_ON
            } else {
                0
            },
        )?;
        let shift = 11 * self.cfg.engine as u8;
        memory(m, SRAM_EN_OF_PRI_0, 0x7ffu64 << shift);
        memory(
            m,
            SRAM_EN_OF_SEC_0,
            if self.cfg.capture { 0x7ffu64 << 22 } else { 0 },
        );
        let flags = if t.trigger == Trigger::Video {
            0
        } else {
            GLOBAL_CON_OPERATION_MODE_CMD_F
        } | if self.cfg.ten_bit {
            GLOBAL_CON_TEN_BPC_MODE_F
        } else {
            0
        };
        update(
            m,
            GLOBAL_CON,
            GLOBAL_CON_TEN_BPC_MODE_F | GLOBAL_CON_OPERATION_MODE_CMD_F | 3,
            flags,
        )?;
        self.cfg.urgent.program(m);
        self.gate(0x0300_0113, t.trigger.control())?;
        self.route()?;
        self.program_mode(t, &fifo, self.pps.as_ref());
        if self.cfg.engine != Engine::Auxiliary {
            let bit = 1 << self.cfg.engine as u8;
            update(
                m,
                PLL_SLEEP_CON,
                bit | (bit << 4) | (1 << 8),
                if self.cfg.pll_sleep {
                    bit | (1 << 8)
                } else {
                    0
                },
            )?;
        }
        if let Err(e) = self.interrupts(true) {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.region = Some(t.bounds());
        self.pending = None;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Arm a command-mode geometry or refresh change for the next submit.
    /// Quiesce the host, update the panel address window and arrange for
    /// all layers to match the new geometry before triggering.
    pub fn mode_set(&mut self, t: Timing) -> Result<()> {
        let old = self.cfg.timing;
        if !matches!(self.state, State::Ready | State::Running) || self.pending() {
            return Err(Error::Invalid(Invalid::State));
        }
        if old.trigger == Trigger::Video
            || old.trigger != t.trigger
            || old.output != t.output
            || old.encoders != t.encoders
            || old.ten_bit != t.ten_bit
        {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        let mut cfg = Config {
            timing: t,
            ..self.cfg
        };
        if cfg.timeouts == Timeouts::for_refresh(old.refresh) {
            cfg.timeouts = Timeouts::for_refresh(t.refresh);
        }
        cfg.validate()?;
        let fifo = Fifo::calculate(cfg.engine, &t, t.bounds())?;
        let params = pps(t)?;
        self.program_mode(t, &fifo, params.as_ref());
        self.region = Some(t.bounds());
        self.pps = params;
        self.cfg = cfg;
        Ok(())
    }
    /// Hold or release the PLL while a host sends out-of-frame commands.
    pub fn pll_awake(&self, on: bool) -> Result<()> {
        if !self.cfg.pll_sleep {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        let bit = 1 << (4 + self.cfg.engine as u8);
        update(
            &self.regs.main,
            PLL_SLEEP_CON,
            bit,
            if on { bit } else { 0 },
        )
    }
    fn trigger(&self, on: bool) -> Result<()> {
        let (mask, bits) = match self.cfg.timing.trigger {
            Trigger::Video => return Ok(()),
            Trigger::Software => (
                SW_TRIG_EN | SW_TRIG_DET_EN | HW_TRIG_EN,
                if on { SW_TRIG_EN | SW_TRIG_DET_EN } else { 0 },
            ),
            _ => (
                HW_TRIG_MASK_DECON | HW_TRIG_EN,
                if on { HW_TRIG_EN } else { HW_TRIG_MASK_DECON },
            ),
        };
        self.gate(mask, bits)
    }
    // linux: decon_reg_set_trigger. The software trigger is a strobe,
    // unlike the hardware TE selector, mask and enable bits.
    fn gate(&self, mask: u32, bits: u32) -> Result<()> {
        let m = &self.regs.main;
        update(m, TRIG_CON, mask, bits)?;
        let stable = mask & (0x0300_0000 | HW_TRIG_MASK_DECON | HW_TRIG_EN);
        if (read(m, TRIG_CON)? ^ bits) & stable != 0 {
            return Err(Error::Device(Fault::Trigger));
        }
        Ok(())
    }
    /// Request an atomic frame, including a start if this is the first.
    /// Call [Self::poll] to release the first command trigger once RUN is set.
    #[inline]
    pub fn submit(&mut self, h: &impl Barrier, frame: &Frame<'_>) -> Result<()> {
        if self.pending() {
            return Err(Error::Invalid(Invalid::Pending));
        }
        if !matches!(self.state, State::Ready | State::Running) {
            return Err(Error::Invalid(Invalid::State));
        }
        let t = self.cfg.timing;
        let region = frame.region.unwrap_or_else(|| t.bounds());
        let fifo = match self.region {
            Some(prev) if prev == region => None,
            Some(_) => Some(Fifo::resize(self.cfg.engine, &t, region)?),
            None => Some(Fifo::calculate(self.cfg.engine, &t, region)?),
        };
        let used = mixer::validate(
            frame.windows,
            self.cfg.windows,
            Rect::from_size(region.width(), region.height()),
        )?;
        if frame.quality.bits() != 0 && !self.cfg.quality {
            return Err(Error::Invalid(Invalid::Color));
        }
        let mask = u32::from(self.cfg.windows) | self.cfg.global() | frame.quality.bits();
        let m = &self.regs.main;
        if read(m, SHD_REG_UP_REQ)? & mask != 0 {
            return Err(Error::Invalid(Invalid::Pending));
        }
        if let Some(fifo) = fifo {
            self.program_mode(t, &fifo, self.pps.as_ref());
            self.region = Some(region);
        }
        mixer::program(
            &self.regs.win,
            &self.regs.wincon,
            frame.windows,
            self.cfg.windows & !used,
            self.cfg.ten_bit,
        );
        // Transfer source ownership before enabling any scanout operation.
        h.fence(Fence::DmaWrite);
        if self.state == State::Ready {
            let both = GLOBAL_CON_DECON_EN | GLOBAL_CON_DECON_EN_F;
            update(m, GLOBAL_CON, both, both)?;
        }
        m.write(SHD_REG_UP_REQ, mask);
        let trigger = t.trigger != Trigger::Video;
        self.pending = Some(Pending { mask, trigger });
        if self.state == State::Running && trigger {
            self.trigger(true)?;
            self.pending = Some(Pending {
                mask,
                trigger: false,
            });
        }
        Ok(())
    }

    /// Check run status, release any pending trigger and check the latch.
    /// A successful latch still precedes frame completion.
    #[inline]
    pub fn poll(&mut self, h: &impl Diag) -> Result<bool> {
        if !matches!(self.state, State::Ready | State::Running) {
            return Err(Error::Invalid(Invalid::State));
        }
        let Some(mut pending) = self.pending else {
            return Err(Error::Invalid(Invalid::State));
        };
        let m = &self.regs.main;
        if self.state == State::Ready {
            if read(m, GLOBAL_CON)? & GLOBAL_CON_RUN_STATUS == 0 {
                return Ok(false);
            }
            enter(h, &mut self.state, State::Running);
        }
        if pending.trigger {
            self.trigger(true)?;
            pending.trigger = false;
            self.pending = Some(pending);
        }
        // Leave W1C acknowledgement to the IRQ owner. A routing conflict can
        // suppress the latch indefinitely, so report it on the polling path too.
        let extra = read(m, DECON_INT_PEND_EXTRA)? & EXTRA;
        if extra != 0 {
            self.on_irq(
                h,
                Irq {
                    pending: INT_PEND_EXTRA,
                    extra,
                },
            )?;
        }
        if read(&self.regs.main, SHD_REG_UP_REQ)? & pending.mask != 0 {
            return Ok(false);
        }
        self.trigger(false)?;
        self.pending = None;
        Ok(true)
    }
    async fn latch(&mut self, h: &(impl Sleep + Diag)) -> Result<()> {
        if self.state == State::Ready {
            wait::bit(
                h,
                Wait::Run,
                &self.regs.main,
                GLOBAL_CON,
                Field::<u32>::bit(4),
                true,
                self.cfg.timeouts.run,
            )
            .await?;
        }
        wait::until(h, Wait::Shadow, self.cfg.timeouts.frame, || {
            match self.poll(h) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    /// Bounded version of [Self::poll]. The caller may resume a cancelled wait.
    pub async fn finish(&mut self, h: &(impl Sleep + Diag)) -> Result<()> {
        if !self.pending() || !matches!(self.state, State::Ready | State::Running) {
            return Err(Error::Invalid(Invalid::State));
        }
        let r = self.latch(h).await;
        if r.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        r
    }
    /// Submit a complete window set and wait for it to latch.
    pub async fn commit(&mut self, h: &impl Hal, frame: &Frame<'_>) -> Result<()> {
        self.submit(h, frame)?;
        self.finish(h).await
    }
    /// Apply status delivered by an external interrupt handler.
    #[inline]
    pub fn on_irq(&mut self, h: &impl Diag, irq: Irq) -> Result<bool> {
        // The IRQ owner may deliver a snapshot while draining. It
        // cannot establish quiescence or retire a pending update.
        if !matches!(self.state, State::Ready | State::Running) {
            return Ok(false);
        }
        if let Err(e) = irq.check() {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        Ok(irq.done())
    }
    /// Wait for a frame-done event when interrupt delivery is not split.
    pub async fn wait_frame(&mut self, h: &(impl Sleep + Diag)) -> Result<()> {
        if self.state != State::Running || self.pending() {
            return Err(Error::Invalid(Invalid::State));
        }
        wait::until(
            h,
            Wait::Frame,
            self.cfg.timeouts.frame,
            || match IrqHandle(&self.regs.main)
                .take_irq()
                .and_then(|irq| self.on_irq(h, irq))
            {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }
    /// Wait for all active fetches to drain.
    pub async fn idle(&self, h: &(impl Sleep + Diag)) -> Result<()> {
        wait::bit(
            h,
            Wait::Idle,
            &self.regs.main,
            GLOBAL_CON,
            Field::<u32>::bit(5),
            true,
            self.cfg.timeouts.frame,
        )
        .await?;
        Ok(())
    }
    /// Toggle link CRC sampling on the main output.
    pub fn crc_enable(&self, on: bool) -> Result<()> {
        let o = self.cfg.timing.output;
        if o == Output::Writeback {
            return Err(Error::Unsupported(Unsupported::Route));
        }
        let r = if o.dp() { DPIF_CRC_CON } else { DSIMIF_CRC_CON };
        update(&self.regs.sub, r.at(o.channel(), 0x1000), 1, u32::from(on))
    }
    /// CRC words for R, G and B. All bit patterns are valid.
    pub fn crc(&self) -> Result<[u32; 3]> {
        let o = self.cfg.timing.output;
        let regs = if o.dp() {
            [DPIF_CRC_DATA_R, DPIF_CRC_DATA_G, DPIF_CRC_DATA_B]
        } else if o.dsi() {
            [DSIMIF_CRC_DATA_R, DSIMIF_CRC_DATA_G, DSIMIF_CRC_DATA_B]
        } else {
            return Err(Error::Unsupported(Unsupported::Route));
        };
        let rgb = regs.map(|r| self.regs.sub.read(r.at(o.channel(), 0x1000)));
        read(
            &self.regs.sub,
            if o.dp() { DPIF_SEL } else { DSIMIF_SEL }.at(o.channel(), 0x1000),
        )?;
        Ok(rgb)
    }
    async fn halt(&self, h: &(impl Sleep + Diag), immediate: bool) -> Result<()> {
        let m = &self.regs.main;
        let (mask, label) = if immediate {
            (3, Wait::Halt)
        } else {
            (GLOBAL_CON_DECON_EN_F, Wait::Drain)
        };
        update(m, GLOBAL_CON, mask, 0)?;
        m.write(SHD_REG_UP_REQ, self.cfg.global());
        wait::bit(
            h,
            label,
            m,
            GLOBAL_CON,
            Field::<u32>::bit(4),
            false,
            self.cfg.timeouts.stop,
        )
        .await?;
        Ok(())
    }
    async fn drain(&self, h: &(impl Sleep + Diag)) -> Result<Stop> {
        if self.cfg.pll_sleep {
            self.pll_awake(true)?;
        }
        self.trigger(false)?;
        let how = match self.halt(h, false).await {
            Ok(()) => Stop::Frame,
            // linux: decon_reg_stop retries a failed per-frame stop with instant off.
            Err(e @ Error::Timeout { .. }) => {
                hw::ignore(h, Wait::Drain, Err::<(), _>(e));
                self.halt(h, true).await?;
                Stop::Immediate
            }
            Err(e) => return Err(e),
        };
        self.interrupts(false)?;
        memory(&self.regs.main, SRAM_EN_OF_PRI_0, 0);
        memory(&self.regs.main, SRAM_EN_OF_SEC_0, 0);
        if self.cfg.timing.output.dp() {
            update(&self.regs.clock, CLOCK_CON, CLOCK_CON_QACTIVE_PLL_ON, 0)?;
        }
        Ok(how)
    }
    /// Mask the trigger, stop at a frame boundary and escalate on timeout.
    /// Keep scanout resources and retry after cancellation.
    pub async fn stop(&mut self, h: &(impl Sleep + Diag)) -> Result<Stop> {
        if matches!(self.state, State::Attached | State::Stopped | State::Reset) {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Stopping);
        let result = self.drain(h).await;
        if result.is_ok() {
            self.pending = None;
        }
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
    /// Reset and return to the trigger-masked configuration.
    pub async fn recover(&mut self, h: &(impl Sleep + Diag)) -> Result<()> {
        self.reset(h).await?;
        self.configure(h)
    }
}
