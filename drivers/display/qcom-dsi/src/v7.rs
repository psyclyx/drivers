//! Qualcomm D-PHY v7.2 with its 3 nm PLL.
//! linux: dsi_phy_hw_v7_2.c and dsi_pll_3nm.c.
//!
//! The lane states and the retention contract are those of the v3
//! [`crate::phy::Phy`]. The register layout, the reference generator vote, the
//! drive controls and the clamps are not, so this is a driver of its own.
//! A single D-PHY link with its own PLL. C-PHY, split link and a PLL shared
//! by two PHYs are not in here.
pub mod pll;
pub mod regs;
mod ulps;
use crate::{
    Error, Fault, Invalid, PhyState, PhyTimeouts, PllState, Result, Wait, posted, read, update,
    verify, wire::swap,
};
use core::time::Duration;
use dsi::link::Lanes;
use hw::{
    Diag, Fence, Field, Hal, Mmio, Sleep,
    lifecycle::enter,
    time::us,
    wait::{self, Delay},
};
use regs::{
    CLK_CFG1, CTRL_0, CTRL_2, CTRL_3, CTRL_4, GLBL_DIGTOP_SPARE10, GLBL_HSTX_STR_CTRL_0,
    GLBL_LPTX_STR_CTRL, GLBL_PEMPH_CTRL_0, GLBL_RESCODE_OFFSET_BOT_CTRL,
    GLBL_RESCODE_OFFSET_TOP_CTRL, GLBL_STR_SWI_CAL_SEL_CTRL, LANE_CFG0, LANE_CFG1, LANE_CTRL0,
    LANE_CTRL1, LANE_CTRL2, LANE_CTRL3, LANE_STATUS0, LANE_STATUS1, LN_CFG0, LN_CFG1, LN_CFG2,
    LN_LPRX_CTRL, LN_PIN_SWAP, LN_TX_DCTRL, PHY_STATUS, PLL_CNTRL, RBUF_CTRL, TIMING_CTRL,
    VREG_CTRL_0, VREG_CTRL_1,
};

const STATE: Error = Error::Invalid(Invalid::State);
/// The PLL window from the base of the PHY. linux: DSI_PHY_TO_PLL_OFFSET.
pub const PLL_OFFSET: usize = 0x500;

/// Settings of one physical pad.
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lane {
    /// LNx_CFG0 through LNx_CFG2.
    pub config: [u8; 3],
    /// Low-power receive strength.
    pub rx: u8,
}

/// High-speed drive of all lanes.
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drive {
    /// From the calibration.
    #[default]
    Calibrated,
    /// The maximum, set by software. OnePlus selects it for panels with
    /// `oplus,enhance_mipi_strength`. linux: oplus_dsi_phy_hw_dphy_enable.
    Strong,
}

/// PHY polls and minimum delays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// The intervals which did not change since v3.
    pub common: PhyTimeouts,
    /// From the vote for the reference generator to the first status read.
    pub vote: Duration,
    /// From the removal of the vote until the PHY may lose its power.
    pub unvote: Duration,
}
impl Timeouts {
    /// linux: dsi_phy_hw_v7_2.c and dsi_pll_3nm.c.
    pub const LINUX: Self = Self {
        common: PhyTimeouts::LINUX,
        vote: us(500),
        unvote: us(2),
    };
}

/// Parameters of the physical link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Logical to physical pad routing.
    pub pads: Lanes,
    /// Enabled data lanes.
    pub count: u8,
    /// Timing bytes in register order, from the panel's timing for this rate.
    pub timing: [u8; 14],
    /// Pad settings, clock last.
    pub lanes: [Lane; 5],
    /// Drive of the high-speed transmitters.
    pub drive: Drive,
    /// Lane rate in bits per second. The termination depends on it.
    pub bit: u32,
    /// Lane and clock timing.
    pub timeouts: Timeouts,
}

/// One PHY register window. The PLL has its window [`PLL_OFFSET`] above it.
pub struct Phy<M> {
    regs: M,
    cfg: Config,
    state: PhyState,
    pll: PllState,
    mask: u32,
    clamped: bool,
    progress: ulps::Progress,
    delay: Delay,
    bias: Delay,
}
/// Termination offsets, top then bottom.
const fn rescode(bit: u32) -> [u32; 2] {
    if bit <= 1_500_000_000 {
        [0x3c, 0x38]
    } else {
        [0x03, 0x3c]
    }
}
impl<M: Mmio> Phy<M> {
    /// Validate the lanes and intervals before touching the bus.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let mask = u32::from(
            cfg.pads
                .mask(cfg.count)
                .map_err(|_| Error::Invalid(Invalid::Link))?,
        ) | 16;
        let t = cfg.timeouts.common;
        if [t.reference, t.lanes, t.lock, t.reset]
            .iter()
            .any(|b| b.poll.is_zero())
            || t.reset.limit < t.reset.poll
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
            delay: Delay::new(),
            bias: Delay::new(),
        })
    }
    /// Last observed lane state.
    pub const fn state(&self) -> PhyState {
        self.state
    }
    /// Whether the local PLL clock path has been confirmed.
    pub const fn pll_state(&self) -> PllState {
        self.pll
    }
    /// Timing and rate for the next [`Self::enable`]. A panel has its own for
    /// each of its refresh rates.
    pub fn retime(&mut self, timing: [u8; 14], bit: u32) -> Result<()> {
        if !matches!(self.state, PhyState::Attached | PhyState::Stopped) || self.clamped {
            return Err(STATE);
        }
        self.cfg.timing = timing;
        self.cfg.bit = bit;
        Ok(())
    }
    // linux: dsi_phy_hw_v7_2_config_lpcdrx. Only the pad with logical lane 0.
    fn receiver(&self, on: bool) -> Result<()> {
        let p = usize::from(self.cfg.pads.pads()[0]);
        let rx = if on { self.cfg.lanes[p].rx } else { 0 };
        posted(&self.regs, LN_LPRX_CTRL.at(p, 0x80), 0xff, u32::from(rx))
    }
    // linux: dsi_phy_hw_dphy_enable.
    fn settings(&self) -> Result<()> {
        let m = &self.regs;
        let map = swap(self.cfg.pads);
        let [top, bottom] = rescode(self.cfg.bit);
        let [select, level] = match self.cfg.drive {
            Drive::Calibrated => [0, 0x88],
            Drive::Strong => [1, 0xff],
        };
        for (r, v) in [
            (CTRL_0, 0x60),
            (PLL_CNTRL, 0),
            (RBUF_CTRL, 0),
            (CTRL_4, 4),
            (LANE_CFG0, map & 255),
            (LANE_CFG1, map >> 8),
            (VREG_CTRL_0, 0x56),
            (VREG_CTRL_1, 0x19),
            (CTRL_3, 0),
            (GLBL_STR_SWI_CAL_SEL_CTRL, select),
            (GLBL_HSTX_STR_CTRL_0, level),
            (GLBL_PEMPH_CTRL_0, 0),
            (GLBL_RESCODE_OFFSET_TOP_CTRL, top),
            (GLBL_RESCODE_OFFSET_BOT_CTRL, bottom),
            (GLBL_LPTX_STR_CTRL, 0x55),
            (CTRL_0, 0x7f),
            (LANE_CTRL0, self.mask),
            (CTRL_2, 0x40),
            (CLK_CFG1, 0),
        ] {
            m.write(r, v);
        }
        for (i, b) in self.cfg.timing.iter().enumerate() {
            m.write(TIMING_CTRL.at(i, 4), u32::from(*b));
        }
        for i in 0..5 {
            m.write(LN_LPRX_CTRL.at(i, 0x80), 0);
            m.write(LN_PIN_SWAP.at(i, 0x80), 0);
        }
        self.receiver(true)?;
        for (i, lane) in self.cfg.lanes.iter().enumerate() {
            for (r, v) in [LN_CFG0, LN_CFG1, LN_CFG2].into_iter().zip(lane.config) {
                m.write(r.at(i, 0x80), u32::from(v));
            }
            m.write(LN_TX_DCTRL.at(i, 0x80), [0x40, 0x40, 0x40, 0x46, 0x41][i]);
        }
        verify(m, CTRL_0, 0x7f, 0x7f)?;
        verify(m, LANE_CTRL0, 0x1f, self.mask)
    }
    /// Vote for the reference, wait for it and configure all lane blocks,
    /// with the PLL off. Call it again if it was cancelled.
    pub async fn enable<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.clamped
            || !matches!(
                self.state,
                PhyState::Attached | PhyState::Stopped | PhyState::Starting
            )
            || self.pending_ulps()
            || self.pll != PllState::Idle
        {
            return Err(STATE);
        }
        self.power_up(h).await
    }
    async fn power_up<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let m = &self.regs;
        if read(m, PLL_CNTRL)? & 1 != 0 {
            return Err(Error::Device(Fault::Pll));
        }
        enter(h, &mut self.state, PhyState::Starting);
        let t = self.cfg.timeouts;
        posted(m, GLBL_DIGTOP_SPARE10, 1, 1)?;
        wait::delay(h, t.vote).await;
        let ready = Field::bit(0);
        if let Err(e) = wait::bit(
            h,
            Wait::Reference,
            m,
            PHY_STATUS,
            ready,
            true,
            t.common.reference,
        )
        .await
        {
            enter(h, &mut self.state, PhyState::Failed);
            return Err(e.into());
        }
        self.settings()?;
        enter(h, &mut self.state, PhyState::Enabled);
        Ok(())
    }
    /// Hold all pads in stop for a bounded interval, then release them.
    /// linux: dsi_phy_hw_v7_2_lane_reset.
    pub async fn reset_lanes<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.clamped
            || !matches!(self.state, PhyState::Enabled | PhyState::Resetting)
            || !self.pll.stable()
        {
            return Err(STATE);
        }
        enter(h, &mut self.state, PhyState::Resetting);
        let m = &self.regs;
        let timeout = self.cfg.timeouts.common.reset;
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
        let next = if result.is_ok() {
            PhyState::Enabled
        } else {
            PhyState::Failed
        };
        enter(h, &mut self.state, next);
        result
    }
    async fn wait_lanes<H: Sleep + Diag + ?Sized>(&self, h: &H, ulps: bool) -> Result<()> {
        let (r, want, label) = if ulps {
            (LANE_STATUS0, 0, Wait::Ulps)
        } else {
            (LANE_STATUS1, self.mask, Wait::Stop)
        };
        wait::until(h, label, self.cfg.timeouts.common.lanes, || {
            match read(&self.regs, r) {
                Ok(v) if v & self.mask == want => Some(Ok(())),
                Ok(_) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    /// Toggle the resync FIFO with the link clocks of DISP_CC on, then give
    /// up the forced clock selection from [`Self::lock`]. The first transfer
    /// after each change of the rate needs it.
    /// linux: dsi_phy_hw_v7_2_toggle_resync_fifo and _reset_clk_en_sel.
    pub fn resync(&mut self) -> Result<()> {
        if self.clamped
            || !matches!(self.state, PhyState::Enabled | PhyState::Sleeping)
            || self.pll != PllState::Active
        {
            return Err(STATE);
        }
        let m = &self.regs;
        posted(m, RBUF_CTRL, 1, 0)?;
        posted(m, RBUF_CTRL, 1, 1)?;
        update(m, CLK_CFG1, 16, 0)?;
        verify(m, CLK_CFG1, 0x30, 0x20)
    }
    /// With the PLL stopped, give up the reference and remove lane power.
    /// Repeat it if it was cancelled.
    pub async fn disable(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.clamped || self.pending_ulps() {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let m = &self.regs;
        if self.pll != PllState::Idle || read(m, PLL_CNTRL)? & 1 != 0 {
            return Err(Error::Device(Fault::Pll));
        }
        self.receiver(false)?;
        for r in [LANE_CTRL1, LANE_CTRL2, LANE_CTRL3] {
            posted(m, r, 31, 0)?;
        }
        // linux: dsi_phy_hw_v7_2_disable.
        posted(m, GLBL_DIGTOP_SPARE10, 1, 0)?;
        h.fence(Fence::Full);
        wait::delay(h, self.cfg.timeouts.unvote).await;
        update(m, CTRL_0, 0x9f, 0)?;
        m.write(LANE_CTRL0, 0);
        posted(m, CTRL_0, 0xff, 0)?;
        enter(h, &mut self.state, PhyState::Stopped);
        Ok(())
    }
}

#[cfg(kani)]
mod proofs {
    use super::{pll::Clocks, rescode};
    use crate::pll::{REF, fixed};

    /// Every plan has an oscillator inside the range of the tables, and its
    /// clocks divide back to the request. The feedback divider is proved by
    /// itself below, for every oscillator there can be. Here it is any
    /// number, and the plan has it for its own oscillator.
    #[kani::proof]
    #[kani::unwind(27)]
    #[kani::stub(crate::pll::fixed, any_fixed)]
    fn dividers() {
        let bit: u32 = kani::any();
        let clocks = Clocks {
            bit,
            bpp: 24,
            lanes: 4,
            spread: None,
        };
        if let Ok(p) = clocks.plan() {
            assert!(bit.is_multiple_of(8));
            assert_eq!(p.vco, (u64::from(bit) * u64::from(p.bit)) << p.out);
            assert!(p.vco >= 599_940_000 && p.vco <= VCO_MAX);
            assert!(p.bit > 0 && p.bit < 16 && p.out < 4);
            assert!(is_fixed(p.vco, p.fixed));
        }
    }
    /// The feedback divider fits its registers and is the exact one rounded
    /// down, for every oscillator that [`dividers`] allows.
    #[kani::proof]
    #[kani::unwind(27)]
    fn feedback() {
        let vco: u64 = kani::any();
        kani::assume(vco <= VCO_MAX);
        assert!(is_fixed(vco, fixed(vco)));
    }
    const VCO_MAX: u64 = 5_000_000_000;
    fn is_fixed(vco: u64, fixed: u32) -> bool {
        let unit = 2 * u64::from(REF);
        // `fixed * unit`, added up in the order in which the solver divides.
        // It is very slow at finding out that another order is the same.
        let mut down = 0;
        for bit in 0..26 {
            down += if fixed >> bit & 1 != 0 {
                unit << bit
            } else {
                0
            };
        }
        let exact = vco << 18;
        fixed < 1 << 26 && down <= exact && exact - down < unit
    }
    // All that `feedback` proves, and no more.
    fn any_fixed(vco: u64) -> u32 {
        assert!(vco <= VCO_MAX);
        let fixed = kani::any();
        kani::assume(is_fixed(vco, fixed));
        fixed
    }
    /// The pixel divider and the ratio of DISP_CC together give the depth.
    #[kani::proof]
    fn pixel() {
        let bpp: u8 = kani::any();
        let lanes: u8 = kani::any();
        if let Some(p) = super::pll::pixel(bpp, lanes) {
            assert!(p.divider > 0 && p.divider < 16 && p.source < 2);
            let source = 1 + u32::from(p.source);
            assert_eq!(
                u32::from(p.divider) * source * u32::from(lanes) * u32::from(p.ratio[1]),
                u32::from(bpp) * u32::from(p.ratio[0])
            );
        }
    }
    #[kani::proof]
    fn termination() {
        for v in rescode(kani::any()) {
            assert!(v < 0x40);
        }
    }
}
