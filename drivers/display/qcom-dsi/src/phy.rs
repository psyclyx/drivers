//! Qualcomm D-PHY v3. linux: dsi_phy_hw_v3_0.c.
mod ulps;
use crate::{
    Error, Fault, Invalid, PllState, Result, Wait, posted, read,
    regs::{
        CLK_CFG1, CTRL0, CTRL2, GLBL_CTRL, LANE_CFG0, LANE_CFG1, LANE_CTRL0, LANE_CTRL1,
        LANE_CTRL2, LANE_CTRL3, LANE_STATUS0, LANE_STATUS1, LN_BOT, LN_CFG0, LN_CFG1, LN_CFG2,
        LN_CFG3, LN_DCTRL, LN_HSTX, LN_LPRX, LN_LPTX, LN_PIN_SWAP, LN_TOP, PHY_STATUS, PLL_CNTRL,
        RBUF_CTRL, TIMING, VREG_CTRL,
    },
    verify,
    wire::swap,
};
use core::{future::Future, time::Duration};
use dsi::{handoff::Setup, link::Lanes};
use hw::{
    Barrier, Bound, Diag, Fence, Field, Hal, Mmio, Sleep,
    lifecycle::enter,
    time::{ms, ns, us},
    wait,
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum PhyState {
    /// No writes issued.
    Attached,
    /// Configuring lane blocks.
    Starting,
    /// Stop-state reset asserted. Retry the reset or disable before reuse.
    Resetting,
    /// Bias and lane settings valid.
    Enabled,
    /// Ultra-low-power state.
    Sleeping,
    /// ULPS retained, power removed under the display clamps.
    Clamped,
    /// Lanes disabled.
    Stopped,
    /// Stop before reuse.
    Failed,
}
hw::staged! {
    PhyState {
        Attached => Attached,
        Starting => Configured,
        Resetting => Reset,
        Enabled => Running,
        Sleeping => Running,
        Clamped => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Electrical settings per pad, clock last.
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lane {
    /// LN_CFG0 through LN_CFG3.
    pub config: [u8; 4],
    /// Low-power transmit strength.
    pub tx: u8,
    /// Low-power receive strength.
    pub rx: u8,
}

/// PHY polls and minimum electrical delays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PhyTimeouts {
    /// Reference voltage ready.
    pub reference: Bound,
    /// Stop and ultra-low-power state transitions.
    pub lanes: Bound,
    /// Repeated force-stop writes, each held for at least one poll interval.
    pub reset: Bound,
    /// Settling after requesting ultra-low-power entry or restoring the lanes.
    pub settle: Duration,
    /// Hold time for the ultra-low-power exit signal.
    pub wake: Duration,
    /// PLL bias settling after either edge.
    pub bias: Duration,
    /// Local PLL lock acquisition.
    pub lock: Bound,
}
impl PhyTimeouts {
    /// linux: dsi_phy_hw_v3_0.c and dsi_pll_10nm.c.
    pub const LINUX: Self = Self {
        reference: Bound::new(ms(1), us(5)),
        lanes: Bound::new(us(100), us(10)),
        reset: Bound::new(ms(2), us(200)),
        settle: us(100),
        wake: ms(1),
        bias: ns(250),
        lock: Bound::new(ms(5), us(100)),
    };
}
/// Physical link parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PhyConfig {
    /// Logical to physical pad routing.
    pub pads: Lanes,
    /// Enabled data lanes.
    pub count: u8,
    /// PHY v3 timing bytes in register order.
    pub timing: [u8; 12],
    /// Drive and lane configuration, clock last.
    pub lanes: [Lane; 5],
    /// Use a shared PLL from a second PHY.
    pub external: bool,
    /// Lane and clock timing.
    pub timeouts: PhyTimeouts,
}

/// What a host needs from its PHY to keep the link over a power collapse. The
/// driver of each PHY version has it, see [`crate::Controller::suspend`].
pub trait Retain {
    /// Enabled data lanes and their pads.
    fn wiring(&self) -> (u8, Lanes);
    /// Last observed lane state.
    fn state(&self) -> PhyState;
    /// Whether the PLL runs, here or in another PHY.
    fn clocked(&self) -> bool;
    /// Whether the local PLL is off.
    fn unclocked(&self) -> bool;
    /// Whether the pads are held for a power collapse.
    fn clamped(&self) -> bool;
    /// Toggle the resync FIFO after the clocks came back.
    fn resync(&mut self) -> Result<()>;
    /// Enter or leave ultra-low power.
    fn ulps<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        entering: bool,
    ) -> impl Future<Output = Result<()>>;
    /// Finish interrupted lane signaling.
    fn settle<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> impl Future<Output = Result<()>>;
    /// Hold the pads in ultra-low power and give up what the PHY may lose.
    fn idle_off<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()>;
    /// Configure the PHY again and request ultra-low power behind the clamps.
    fn idle_on<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> impl Future<Output = Result<()>>;
    /// Release the pads.
    fn release<H: Barrier + ?Sized>(&mut self, h: &H) -> Result<()>;
}

/// One PHY register window. Clock synthesis uses the separate PLL region.
pub struct Phy<M> {
    pub(crate) regs: M,
    pub(crate) cfg: PhyConfig,
    pub(crate) state: PhyState,
    pub(crate) pll: PllState,
    mask: u32,
    pub(crate) clamped: bool,
    progress: ulps::Progress,
    delay: wait::Delay,
    pub(crate) bias: wait::Delay,
}
impl<M: Mmio> Phy<M> {
    /// Validate lane count before touching the bus.
    pub fn new(regs: M, cfg: PhyConfig) -> Result<Self> {
        let mask = u32::from(
            cfg.pads
                .mask(cfg.count)
                .map_err(|_| Error::Invalid(Invalid::Link))?,
        ) | 16;
        if cfg.timeouts.reference.poll.is_zero()
            || cfg.timeouts.lanes.poll.is_zero()
            || cfg.timeouts.lock.poll.is_zero()
            || cfg.timeouts.reset.poll.is_zero()
            || cfg.timeouts.reset.limit < cfg.timeouts.reset.poll
        {
            return Err(Error::Invalid(Invalid::Timing));
        }
        Ok(Self {
            regs,
            cfg,
            state: PhyState::Attached,
            pll: PllState::Idle,
            mask,
            clamped: false,
            progress: ulps::Progress::Idle,
            delay: wait::Delay::new(),
            bias: wait::Delay::new(),
        })
    }
    /// Last observed lane state.
    pub const fn state(&self) -> PhyState {
        self.state
    }
    fn receiver(&self, on: bool) -> Result<()> {
        let p = usize::from(self.cfg.pads.pads()[0]);
        posted(
            &self.regs,
            LN_LPRX.at(p, 0x80),
            0xff,
            if on {
                u32::from(self.cfg.lanes[p].rx)
            } else {
                0
            },
        )
    }
    fn settings(&self, m: &Setup<&M>) -> Result<()> {
        m.set(GLBL_CTRL, 0xff, 0x10)?;
        m.set(VREG_CTRL, 0xff, 0x59)?;
        let map = swap(self.cfg.pads);
        m.set(LANE_CFG0, 0xff, map & 255)?;
        m.set(LANE_CFG1, 0xff, map >> 8)?;
        for (i, b) in self.cfg.timing.iter().enumerate() {
            m.set(TIMING.at(i, 4), 0xff, u32::from(*b))?;
        }
        m.set(CTRL0, 0xff, 0x7f)?;
        m.set(LANE_CTRL0, 0x1f, 0x1f)?;
        m.set(CTRL2, 0xff, 0x40)?;
        // PLL lock subsequently installs the active pixel source and gate.
        m.transient(CLK_CFG1, u32::from(self.cfg.external) << 2);
        let receiver = usize::from(self.cfg.pads.pads()[0]);
        for (i, lane) in self.cfg.lanes.iter().enumerate() {
            m.set(LN_LPTX.at(i, 0x80), 0xff, u32::from(lane.tx))?;
            if i == receiver {
                m.transient(LN_LPRX.at(i, 0x80), 0);
            } else {
                m.set(LN_LPRX.at(i, 0x80), 0xff, 0)?;
            }
            m.set(LN_PIN_SWAP.at(i, 0x80), 0xff, 0)?;
            m.set(LN_HSTX.at(i, 0x80), 0xff, 0x88)?;
        }
        m.set(
            LN_LPRX.at(receiver, 0x80),
            0xff,
            u32::from(self.cfg.lanes[receiver].rx),
        )?;
        for (i, lane) in self.cfg.lanes.iter().enumerate() {
            for (r, v) in [LN_CFG0, LN_CFG1, LN_CFG2, LN_CFG3]
                .into_iter()
                .zip(lane.config)
            {
                m.set(r.at(i, 0x80), 0xff, u32::from(v))?;
            }
            m.set(LN_TOP.at(i, 0x80), 0xff, 0)?;
            m.set(LN_BOT.at(i, 0x80), 0xff, 0)?;
            m.set(LN_DCTRL.at(i, 0x80), 0xff, [0, 0, 0, 4, 1][i])?;
        }
        Ok(())
    }
    pub(crate) fn verify_lanes(&self) -> Result<()> {
        let m = Setup::Verify(&self.regs);
        m.set(PHY_STATUS, 1, 1)?;
        m.set(LANE_STATUS0, self.mask, self.mask)?;
        for r in [LANE_CTRL1, LANE_CTRL2, LANE_CTRL3] {
            m.set(r, 31, 0)?;
        }
        self.settings(&m)
    }
    /// Wait for the reference and configure all lane blocks, with PLL off.
    pub async fn enable<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.clamped
            || !matches!(self.state, PhyState::Attached | PhyState::Stopped)
            || self.pll != PllState::Idle
        {
            return Err(Error::Invalid(Invalid::State));
        }
        self.power_up(h).await
    }
    async fn power_up<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let m = &self.regs;
        if read(m, PLL_CNTRL)? & 1 != 0 {
            return Err(Error::Device(Fault::Pll));
        }
        enter(h, &mut self.state, PhyState::Starting);
        if let Err(e) = wait::bit(
            h,
            Wait::Reference,
            m,
            PHY_STATUS,
            Field::bit(0),
            true,
            self.cfg.timeouts.reference,
        )
        .await
        {
            enter(h, &mut self.state, PhyState::Failed);
            return Err(e.into());
        }
        m.write(CTRL0, 0x60);
        m.write(PLL_CNTRL, 0);
        m.write(RBUF_CTRL, 0);
        self.settings(&Setup::Program(m))?;
        verify(m, CTRL0, 0x7f, 0x7f)?;
        verify(m, LANE_CTRL0, 0x1f, 0x1f)?;
        enter(h, &mut self.state, PhyState::Enabled);
        Ok(())
    }
    /// Hold all pads in stop for a bounded interval, then release the override.
    pub async fn reset_lanes<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.clamped
            || !matches!(self.state, PhyState::Enabled | PhyState::Resetting)
            || !self.pll.stable()
        {
            return Err(Error::Invalid(Invalid::State));
        }
        // linux: dsi_phy_hw_v3_0_lane_reset. A stuck lane needs a fresh
        // write on every attempt. Leave an interrupted sequence visible.
        enter(h, &mut self.state, PhyState::Resetting);
        let m = &self.regs;
        let timeout = self.cfg.timeouts.reset;
        let mut w = wait::Paced::start(h, Wait::Stop, timeout);
        let result = loop {
            m.write(LANE_CTRL3, 0x1f);
            h.fence(Fence::Full);
            wait::delay(h, timeout.poll).await;
            let status = read(m, LANE_STATUS1)?;
            if status & 0x1f == 0x1f {
                break w.ready(Ok(()));
            }
            if w.expired()
                && let Err(e) = w.not_yet(status).await
            {
                break Err(Error::from(e));
            }
        };
        m.write(LANE_CTRL3, 0);
        h.fence(Fence::Full);
        read(m, LANE_STATUS1)?;
        if result.is_ok() {
            enter(h, &mut self.state, PhyState::Enabled);
        } else {
            enter(h, &mut self.state, PhyState::Failed);
        }
        result
    }
    async fn lanes<H: Sleep + Diag + ?Sized>(&self, h: &H, ulps: bool) -> Result<()> {
        let (r, want, label) = if ulps {
            (LANE_STATUS0, 0, Wait::Ulps)
        } else {
            (LANE_STATUS1, self.mask, Wait::Stop)
        };
        wait::until(h, label, self.cfg.timeouts.lanes, || {
            match read(&self.regs, r) {
                Ok(v) if v & self.mask == want => Some(Ok(())),
                Ok(_) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    /// Toggle resync after a rate change.
    pub fn resync(&mut self) -> Result<()> {
        if self.clamped
            || !matches!(self.state, PhyState::Enabled | PhyState::Sleeping)
            || !self.pll.stable()
        {
            return Err(Error::Invalid(Invalid::State));
        }
        posted(&self.regs, RBUF_CTRL, 1, 0)?;
        posted(&self.regs, RBUF_CTRL, 1, 1)
    }
    /// After the PLL is stopped, remove lane power.
    pub fn disable(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.clamped || self.pending_ulps() {
            return Err(Error::Invalid(Invalid::Busy));
        }
        self.power_down(h, false)
    }
    fn power_down(&mut self, h: &(impl Diag + ?Sized), retain: bool) -> Result<()> {
        let m = &self.regs;
        if self.pll != PllState::Idle || read(m, PLL_CNTRL)? & 1 != 0 {
            return Err(Error::Device(Fault::Pll));
        }
        self.receiver(false)?;
        if !retain {
            for r in [LANE_CTRL1, LANE_CTRL2, LANE_CTRL3] {
                posted(m, r, 31, 0)?;
            }
        }
        m.write(CTRL0, read(m, CTRL0)? & !0x1f);
        posted(m, LANE_CTRL0, 31, 0)?;
        posted(m, CTRL0, 0x7f, 0)?;
        self.progress = ulps::Progress::Idle;
        self.clamped = retain;
        enter(
            h,
            &mut self.state,
            if retain {
                PhyState::Clamped
            } else {
                PhyState::Stopped
            },
        );
        Ok(())
    }
}
