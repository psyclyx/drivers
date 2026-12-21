//! Host lifecycle and frame IRQs. linux: dsim_reg_init, dsim_reg_start,
//! dsim_reg_stop_and_enter_ulps and dsim_reg_exit_ulps_and_start.
use crate::{
    Clock, Error, Fault, Invalid, Mode, Result, Timing, Unsupported, Wait,
    io::Batch,
    read,
    regs::{
        BIST_CTRL0, CLK_CTRL, CMD_CONFIG, CMD_TE_CTRL0, CMD_TE_CTRL1, CONFIG, CPRS_CTRL,
        DESKEW_CTRL, DISP_DPU_MIPI_PHY_CON, DPHY_STATUS, ESCMODE, FIFOCTRL, FRAME_DONE, HPORCH,
        INTMSK, INTSRC, IRQ_MASK, LINK_CLK, LINK_STATUS0, NONCONT, NUM_OF_TRANSFER, OPTION_SUITE,
        PH_EMPTY, PL_EMPTY, PLL_CON, PLL_EN, PLL_SLEEP, PLL_STAT0, RESOL, RX_EMPTY, RX_TE,
        SFR_CTRL, SLICE01, SLICE23, SWRST, SYNC, THRESHOLD, TIMEOUT, TX_HS, ULPS_CLK, ULPS_DATA,
        ULPS_ENTER, ULPS_LEAVE, UNDER_RUN, UNDERRUN_CTRL, USE_SDW, VERSION, VFP_DETAIL,
        VIDEO_TIMER, VPORCH, VT_HTIMING0, VT_HTIMING1, VT_STATUS, WORDCLK,
    },
    update,
};
use core::time::Duration;
use hw::{
    Bound, Diag, Field, Mmio, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

const BAD: Error = Error::Invalid(Invalid::State);
const BUSY: Error = Error::Invalid(Invalid::Busy);
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Bound, register state unknown.
    Attached,
    /// Link, PHY or command reset in progress. Recover before reuse.
    Reset,
    /// PHY and timing configured.
    Ready,
    /// Command and frame engine active.
    Running,
    /// Link off with panel in ultra-low-power mode.
    Ulps,
    /// PHY powered down.
    Stopped,
    /// Reset or recovery required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Reset => Reset,
        Ready => Configured,
        Running => Running,
        Ulps => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// D-PHY reset in DISP SYSREG.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Instance {
    /// M0.
    Primary = 0,
    /// M1.
    Secondary = 1,
}

/// Panel ULPS entry convention.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ddi {
    /// Keep the entry request asserted until wake.
    Normal,
    /// Deassert the entry request during sleep and re-enter before exit.
    Samsung,
}

/// Test image for panel diagnostics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pattern {
    /// Color bars.
    ColorBar = 0,
    /// Gray gradient.
    Gray = 1,
    /// User programmable color.
    User = 2,
    /// PRBS7.
    Random = 3,
}

/// Control path bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Reset, lane power and clock transitions.
    pub phy: Bound,
    /// End of video transmission.
    pub idle: Bound,
    /// TX FIFO drain.
    pub write: Bound,
    /// Receive turnaround.
    pub read: Bound,
    /// Normal ULPS wakeup delay.
    pub wake: Duration,
    /// Samsung DDI wakeup delay.
    pub samsung_wake: Duration,
}

impl Timeouts {
    /// linux: CAL readl_poll_timeout_atomic and MIPI_WR/RD_TIMEOUT.
    pub const LINUX: Self = Self {
        phy: Bound::new(ms(2), us(10)),
        idle: Bound::new(us(8500), us(10)),
        write: Bound::new(ms(80), us(10)),
        read: Bound::new(ms(100), us(10)),
        wake: ms(1),
        samsung_wake: us(100),
    };
}
/// Host setup, independent of resources and board wiring.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Reset line.
    pub instance: Instance,
    /// Per-link transport timing.
    pub mode: Mode,
    /// Clock parameters.
    pub clock: Clock,
    /// ULPS handshake.
    pub ddi: Ddi,
    /// Allow the PLL to sleep in idle.
    pub pll_sleep: bool,
    /// Invert clock (bit 0) or data pairs (bits 1 through 4).
    pub invert: u8,
    /// Analog clock pair swap.
    pub swap_clk: bool,
    /// Control bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// Standard reset and ULPS sequencing without pair swaps.
    pub const fn new(instance: Instance, mode: Mode, clock: Clock) -> Self {
        Self {
            instance,
            mode,
            clock,
            ddi: Ddi::Normal,
            pll_sleep: false,
            invert: 0,
            swap_clk: false,
            timeouts: Timeouts::LINUX,
        }
    }
    fn validate(self) -> Result<Timing> {
        let t = self.timeouts;
        if self.invert > 31
            || [t.phy, t.idle, t.write, t.read]
                .iter()
                .any(|b| b.poll.is_zero())
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        self.clock.validate()?;
        Timing::calculate(self.mode, self.clock.mbps)
    }
}
/// Frame-level events acknowledged by the interrupt handler.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Frame complete.
    pub done: bool,
    /// Tearing-effect signal.
    pub te: bool,
    /// Video timing edge.
    pub video: bool,
    /// Scanout underrun.
    pub underrun: bool,
}

/// Clonable frame interrupt ownership. Command events stay with the owner.
#[derive(Clone)]
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot and acknowledge only the frame events.
    pub fn take_irq(&self) -> Result<Irq> {
        let bits = read(&self.0, INTSRC)? & IRQ_MASK;
        if bits != 0 {
            self.0.write(INTSRC, bits);
        }
        Ok(Irq {
            done: bits & FRAME_DONE != 0,
            te: bits & RX_TE != 0,
            video: bits & VT_STATUS != 0,
            underrun: bits & UNDER_RUN != 0,
        })
    }
}
/// A single host. M, P, B and S allow distinct mapping types per window.
pub struct Controller<M, P = M, B = M, S = M> {
    pub(crate) m: M,
    pub(crate) phy: P,
    pub(crate) bias: B,
    pub(crate) sys: S,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) batch: Batch,
    pub(crate) inflight: bool,
    pub(crate) hop_pending: Option<Clock>,
    t: Timing,
    irq: bool,
    waking: bool,
}
impl<M: Mmio, P: Mmio, B: Mmio, S: Mmio> Controller<M, P, B, S> {
    /// Bind apertures without register access.
    pub fn new(m: M, phy: P, bias: B, sys: S, cfg: Config) -> Result<Self> {
        let t = cfg.validate()?;
        Ok(Self {
            m,
            phy,
            bias,
            sys,
            cfg,
            state: State::Attached,
            batch: Batch::EMPTY,
            inflight: false,
            hop_pending: None,
            t,
            irq: false,
            waking: false,
        })
    }
    /// Current controller state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Committed clock and transport settings.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Programmed frame fields.
    pub const fn timing(&self) -> Timing {
        self.t
    }
    /// Detect the controller revision.
    pub fn version(&self) -> Result<u32> {
        let v = read(&self.m, VERSION)?;
        if v >> 24 != 2 {
            return Err(Error::Unsupported(Unsupported::Version(v)));
        }
        Ok(v)
    }
    /// Register-only interrupt handle.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.m.clone())
    }
    /// Enable or mask frame interrupts. Completion and error bits are polled.
    /// With the link stopped, configured or asleep, cache the selection
    /// until the next start without touching the gated aperture.
    pub fn interrupts(&mut self, en: bool) -> Result<()> {
        match self.state {
            State::Attached | State::Running => {
                read(&self.m, INTSRC)?;
                self.mask(en)?;
            }
            State::Reset | State::Failed => return Err(BAD),
            State::Ready | State::Ulps | State::Stopped => {}
        }
        self.irq = en;
        Ok(())
    }
    fn mask(&self, en: bool) -> Result<()> {
        // linux: CAL 9865 regs-dsim.h defines INTMSK bits 31 through 13.
        let expected = if en { !IRQ_MASK } else { u32::MAX };
        self.m.write(INTMSK, expected);
        let actual = self.m.read(INTMSK);
        if actual == u32::MAX {
            // Fully masked is valid, so check a distinct presence register.
            self.version()?;
        }
        if (actual ^ expected) & 0xffff_e000 != 0 {
            return Err(Error::Device(Fault::InterruptMask));
        }
        Ok(())
    }
    fn restore_irq(&self) -> Result<()> {
        self.m.write(INTSRC, u32::MAX);
        self.mask(self.irq)
    }
    fn idle(&self) -> Result<()> {
        if self.hop_pending.is_some() || self.batch.count != 0 || self.inflight {
            return Err(BUSY);
        }
        Ok(())
    }
    /// Adopt an already running firmware link after checking its mode,
    /// PLL lock, lane enables, frequency and packet engine.
    pub fn adopt(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Attached {
            return Err(BAD);
        }
        self.version()?;
        let p = self.cfg.clock.pll;
        let pll = read(&self.phy, PLL_CON)?;
        let busy = read(&self.m, FIFOCTRL)? & (PH_EMPTY | PL_EMPTY | RX_EMPTY)
            != (PH_EMPTY | PL_EMPTY | RX_EMPTY);
        if busy
            || pll & (PLL_EN | 0x73f) != (PLL_EN | u32::from(p.s) << 8 | u32::from(p.p))
            || read(&self.phy, PLL_CON.at(1, 4))? & 65535 != u32::from(p.k.cast_unsigned())
            || read(&self.phy, PLL_CON.at(2, 4))? & 0x3ff != u32::from(p.m)
            || read(&self.phy, PLL_STAT0)? & 1 == 0
            || read(&self.m, CLK_CTRL)? & (LINK_CLK | TX_HS) != (LINK_CLK | TX_HS)
            || read(&self.m, CONFIG)? & 0x0cfd_ffff != self.t.config & 0x0cfd_ffff
            || read(&self.m, RESOL)? != self.t.resolution
        {
            return Err(Error::Device(Fault::Handoff));
        }
        self.restore_irq()?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    async fn reset(&self, h: &(impl Sleep + Diag + ?Sized), function: bool) -> Result<()> {
        let bit = if function { 8 } else { 0 };
        update(&self.m, SWRST, 1 << bit, 1 << bit)?;
        wait::bit(
            h,
            Wait::Reset,
            &self.m,
            SWRST,
            Field::<u32>::bit(bit),
            false,
            self.cfg.timeouts.phy,
        )
        .await?;
        Ok(())
    }
    fn program(&self, t: Timing, mode: Mode) -> Result<()> {
        let m = &self.m;
        let video = mode.video();
        update(m, SFR_CTRL, 2, 2)?;
        update(
            m,
            CLK_CTRL,
            NONCONT | 1 << 24,
            if mode.link.continuous { 0 } else { NONCONT },
        )?;
        update(m, DESKEW_CTRL, 1 << 15, 0)?;
        m.write(TIMEOUT, 0xff_ffff);
        m.write(ESCMODE, 10 << 21);
        m.write(UNDERRUN_CTRL, u32::from(t.underrun));
        update(m, OPTION_SUITE, 1 << 10, u32::from(!video) << 10)?;
        m.write(THRESHOLD, t.threshold);
        m.write(RESOL, t.resolution);
        if video {
            m.write(VPORCH, t.porch[1]);
            m.write(VFP_DETAIL, 4 << 16 | 2);
            m.write(HPORCH, t.porch[0]);
            m.write(SYNC, t.porch[2]);
        }
        m.write(NUM_OF_TRANSFER, t.transfers);
        update(m, SFR_CTRL, 1, 1)?;
        let sleep = if self.cfg.pll_sleep { PLL_SLEEP } else { 0 };
        m.write(CONFIG, t.config | sleep);
        m.write(CPRS_CTRL, t.compression);
        m.write(SLICE01, t.slices[0]);
        m.write(SLICE23, t.slices[1]);
        m.write(CMD_CONFIG, if video { 32 } else { 0 });
        if video {
            m.write(VT_HTIMING0, t.period[0]);
            m.write(VT_HTIMING1, t.period[1]);
            m.write(VIDEO_TIMER, t.video_timer);
        } else {
            m.write(CMD_TE_CTRL0, t.te[0]);
            m.write(CMD_TE_CTRL1, t.te[1]);
        }
        read(m, CONFIG)?;
        Ok(())
    }
    async fn init(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        update(
            &self.sys,
            DISP_DPU_MIPI_PHY_CON,
            1 << (4 + self.cfg.instance as u8),
            0,
        )?;
        update(&self.m, CLK_CTRL, LINK_CLK, 0)?;
        self.reset(h, false).await?;
        let lanes = self.t.config & 31;
        update(&self.m, CONFIG, 31, lanes)?;
        let escape = (lanes >> 1 | 16) << 8;
        update(&self.m, CLK_CTRL, 0x1f00 | WORDCLK, escape | WORDCLK)?;
        self.phy_reset(false)?;
        self.power_on(h).await?;
        self.phy_reset(true)?;
        update(&self.m, CLK_CTRL, LINK_CLK, LINK_CLK)?;
        self.program(self.t, self.cfg.mode)
    }
    /// Reset and program the idle host. An already locked PHY requires
    /// an explicit [Self::adopt] or [Self::stop] first.
    pub async fn configure(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(BAD);
        }
        self.version()?;
        if read(&self.phy, PLL_STAT0)? & 1 != 0 {
            return Err(BUSY);
        }
        enter(h, &mut self.state, State::Reset);
        let result = async {
            self.init(h).await?;
            // A full link reset does not wake a panel that entered ULPS
            // before an interrupted suspend or firmware handoff.
            if read(&self.m, DPHY_STATUS)? & (ULPS_CLK | ULPS_DATA) != 0 {
                self.wake_lanes(h).await?;
            }
            Ok(())
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Ready
            } else {
                State::Failed
            },
        );
        result
    }
    async fn hs(&self, h: &(impl Sleep + Diag + ?Sized), en: bool) -> Result<()> {
        update(&self.m, CLK_CTRL, TX_HS, if en { TX_HS } else { 0 })?;
        if (read(&self.m, CLK_CTRL)? & TX_HS != 0) != en {
            return Err(Error::Device(Fault::HighSpeed));
        }
        if !en || self.cfg.mode.link.continuous {
            let (wait_for, bit) = if en {
                (Wait::HighSpeed, 10)
            } else {
                (Wait::Stop, 8)
            };
            wait::bit(
                h,
                wait_for,
                &self.m,
                DPHY_STATUS,
                Field::<u32>::bit(bit),
                true,
                self.cfg.timeouts.phy,
            )
            .await?;
        }
        Ok(())
    }
    /// Request high-speed operation and enable the selected frame events.
    pub async fn start(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Ready {
            return Err(BAD);
        }
        enter(h, &mut self.state, State::Reset);
        if let Err(e) = self.hs(h, true).await.and_then(|()| self.restore_irq()) {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    /// Reprogram the shadow timing and DSC packetization while the
    /// display engine is quiesced. Physical lane count is unchanged.
    pub fn mode_set(&mut self, mode: Mode) -> Result<()> {
        if !matches!(self.state, State::Running | State::Ready) {
            return Err(BAD);
        }
        self.idle()?;
        if mode.link.lanes != self.cfg.mode.link.lanes
            || mode.link.continuous != self.cfg.mode.link.continuous
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        let t = Timing::calculate(mode, self.cfg.clock.mbps)?;
        self.program(t, mode)?;
        self.cfg.mode = mode;
        self.t = t;
        Ok(())
    }
    /// Change only the active window for a partial update. Compressed
    /// rectangles must be a whole number of slices in both directions.
    pub fn window(&self, width: u16, height: u16) -> Result<()> {
        if self.state != State::Running || self.cfg.mode.video() {
            return Err(BAD);
        }
        self.idle()?;
        let l = self.cfg.mode.link;
        if width == 0 || height == 0 || width > l.mode.hdisplay || height > l.mode.vdisplay {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let mut active = u32::from(width);
        if let Some(c) = l.compression {
            let g = c.geometry;
            if !width.is_multiple_of(g.slice_width) || !height.is_multiple_of(g.slice_height) {
                return Err(Error::Invalid(Invalid::Timing));
            }
            let n = u32::from(width / g.slice_width);
            if !matches!(n, 1 | 2 | 4) {
                return Err(Error::Unsupported(Unsupported::Slices));
            }
            active = crate::timing::compressed_width(g.slice_width) * n;
            update(&self.m, CPRS_CTRL, 7, n)?;
        }
        self.m.write(RESOL, u32::from(height) << 16 | active);
        self.m.write(THRESHOLD, active);
        self.m.write(NUM_OF_TRANSFER, u32::from(height));
        read(&self.m, RESOL)?;
        Ok(())
    }
    /// Stage an M/K change within the same D-PHY timing bin. Issue
    /// [Self::finish_hop] after the scanout shadow trigger.
    pub fn hop(&mut self, clock: Clock) -> Result<()> {
        if self.state != State::Running {
            return Err(BAD);
        }
        self.idle()?;
        clock.validate()?;
        let old = self.cfg.clock;
        let div = crate::clock::escape;
        if clock.pll.p != old.pll.p
            || clock.pll.s != old.pll.s
            || clock.dither != old.dither
            || div(clock.mbps, clock.escape)? != div(old.mbps, old.escape)?
            || crate::clock::cycles(old.mbps)? != crate::clock::cycles(clock.mbps)?
            || (clock.mbps >= 1500) != (old.mbps >= 1500)
        {
            return Err(Error::Unsupported(Unsupported::Hopping));
        }
        Timing::calculate(self.cfg.mode, clock.mbps)?;
        update(&self.m, CONFIG, PLL_SLEEP, 0)?;
        update(&self.phy, PLL_CON.at(2, 4), USE_SDW, USE_SDW)?;
        update(
            &self.phy,
            PLL_CON.at(8, 4),
            65535,
            450 * u32::from(clock.pll.p),
        )?;
        self.fraction(clock)?;
        update(&self.m, OPTION_SUITE, 1, 1)?;
        self.hop_pending = Some(clock);
        Ok(())
    }
    /// Acknowledge shadow completion and install the new TE/porch timing.
    pub fn finish_hop(&mut self) -> Result<()> {
        let clock = self.hop_pending.ok_or(BAD)?;
        if read(&self.phy, PLL_STAT0)? & 1 == 0 {
            return Err(Error::Device(Fault::Pll));
        }
        update(&self.phy, PLL_CON.at(2, 4), USE_SDW, 0)?;
        update(&self.m, OPTION_SUITE, 1, 0)?;
        let t = Timing::calculate(self.cfg.mode, clock.mbps)?;
        self.program(t, self.cfg.mode)?;
        self.t = t;
        self.cfg.clock = clock;
        self.hop_pending = None;
        Ok(())
    }
    /// Full rate change with clock and PHY restart. Quiesce scanout
    /// and coordinate the panel's matching frequency change externally.
    pub async fn reclock(&mut self, h: &(impl Sleep + Diag + ?Sized), clock: Clock) -> Result<()> {
        if self.state != State::Running {
            return Err(BAD);
        }
        self.idle()?;
        let cfg = Config { clock, ..self.cfg };
        let t = cfg.validate()?;
        self.stop(h).await?;
        self.cfg = cfg;
        self.t = t;
        self.configure(h).await?;
        self.start(h).await
    }
    /// Test pattern generator.
    pub fn pattern(&self, pattern: Option<Pattern>) -> Result<()> {
        if self.state != State::Running {
            return Err(BAD);
        }
        self.idle()?;
        let bits = pattern.map_or(0, |v| 4505 << 8 | 1 << 4 | (v as u32) << 1 | 1);
        update(&self.m, BIST_CTRL0, 0xffff_ff1f, bits)
    }
    async fn wait_ulps(&self, h: &(impl Sleep + Diag + ?Sized), en: bool) -> Result<()> {
        let expected = if en {
            ULPS_CLK | ((self.t.config & 0x1e) << 3)
        } else {
            0
        };
        wait::until(h, Wait::Ulps, self.cfg.timeouts.phy, || {
            match read(&self.m, DPHY_STATUS) {
                Err(e) => Some(Err(e)),
                Ok(v) if v & (ULPS_CLK | ULPS_DATA) == expected => Some(Ok(())),
                Ok(_) => None,
            }
        })
        .await?
    }
    async fn sleep_lanes(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        update(&self.m, ESCMODE, ULPS_ENTER, ULPS_ENTER)?;
        self.wait_ulps(h, true).await?;
        if self.cfg.ddi == Ddi::Samsung {
            update(&self.m, ESCMODE, ULPS_ENTER, 0)?;
        }
        Ok(())
    }
    async fn wake_lanes(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.cfg.ddi == Ddi::Samsung {
            update(&self.m, ESCMODE, ULPS_ENTER, ULPS_ENTER)?;
            self.wait_ulps(h, true).await?;
        }
        self.waking = true;
        self.finish_wake(h).await
    }
    async fn finish_wake(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if !self.waking {
            return Ok(());
        }
        // A cancellation may interrupt the MARK1 interval. Reasserting
        // the request and waiting the full minimum is conservative.
        update(&self.m, ESCMODE, ULPS_LEAVE, ULPS_LEAVE)?;
        self.wait_ulps(h, false).await?;
        let (delay, first, last) = match self.cfg.ddi {
            Ddi::Normal => (self.cfg.timeouts.wake, ULPS_LEAVE, ULPS_ENTER),
            Ddi::Samsung => (self.cfg.timeouts.samsung_wake, ULPS_ENTER, ULPS_LEAVE),
        };
        wait::delay(h, delay).await;
        update(&self.m, ESCMODE, first, 0)?;
        update(&self.m, ESCMODE, last, 0)?;
        self.waking = false;
        Ok(())
    }
    async fn video_idle(&self, h: &(impl Sleep + Diag + ?Sized), config: u32) -> Result<()> {
        if config & 1 << 18 != 0 {
            wait::bit(
                h,
                Wait::Idle,
                &self.m,
                LINK_STATUS0,
                Field::<u32>::bit(24),
                false,
                self.cfg.timeouts.idle,
            )
            .await?;
        }
        Ok(())
    }
    async fn down(&mut self, h: &(impl Sleep + Diag + ?Sized), sleep: bool) -> Result<()> {
        let config = read(&self.m, CONFIG)?;
        let active = (config & 0x1e).count_ones() as u8;
        let data = if self.state == State::Attached {
            active
        } else {
            // An interrupted firmware takeover can have more active
            // lanes than our requested mode.
            self.cfg.mode.link.lanes.max(active)
        };
        enter(h, &mut self.state, State::Reset);
        if !sleep {
            self.finish_wake(h).await?;
            // dsim_reg_stop waits before disabling the video clock.
            self.video_idle(h, config).await?;
        }
        self.m.write(INTSRC, u32::MAX);
        self.mask(false)?;
        self.hs(h, false).await?;
        if sleep {
            self.sleep_lanes(h).await?;
            // dsim_reg_stop_and_enter_ulps waits after lane entry.
            self.video_idle(h, config).await?;
        }
        update(&self.m, CLK_CTRL, LINK_CLK, 0)?;
        self.phy_reset(false)?;
        self.power_off(h, data).await?;
        self.reset(h, false).await
    }
    /// Enter ULPS and gate the D-PHY. The caller may then gate the domain.
    pub async fn suspend(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(BAD);
        }
        self.idle()?;
        let result = self.down(h, true).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Ulps
            } else {
                State::Failed
            },
        );
        result
    }
    /// Bring the PHY back, exit ULPS and restore high-speed operation.
    pub async fn resume(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Ulps {
            return Err(BAD);
        }
        enter(h, &mut self.state, State::Reset);
        let result = async {
            self.init(h).await?;
            self.wake_lanes(h).await
        }
        .await;
        if let Err(e) = result {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        enter(h, &mut self.state, State::Ready);
        self.start(h).await
    }
    /// Shut down the link, also usable for explicit firmware takeover.
    pub async fn stop(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state == State::Stopped {
            return Ok(());
        }
        if self.state == State::Ulps {
            return Err(BAD);
        }
        if !matches!(self.state, State::Failed | State::Reset) {
            self.idle()?;
        }
        self.version()?;
        // From here on only a complete stop can abandon a partial link
        // transition. Command recovery must never revive a gated PHY.
        self.batch = Batch::EMPTY;
        self.inflight = false;
        self.hop_pending = None;
        let result = self.down(h, false).await;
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
    /// Flush the command engine after an aborted batch or failed transfer.
    /// Retry after an interrupted function reset. PHY faults require
    /// a full stop and reconfiguration.
    pub async fn recover(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Running | State::Failed | State::Reset)
            || !self.inflight && self.batch.count == 0
        {
            return Err(BAD);
        }
        enter(h, &mut self.state, State::Reset);
        if let Err(e) = self.reset(h, true).await.and_then(|()| self.restore_irq()) {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.inflight = false;
        self.batch = Batch::EMPTY;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
