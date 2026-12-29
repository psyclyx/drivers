//! 10 nm DSI PLL. linux: dsi_pll_10nm.c.
use crate::{
    Error, Fault, Invalid, Phy, PhyState, Result, Wait, read,
    regs::{
        CLK_CFG0, CLK_CFG1, CTRL0, CTRL2, GLBL_CTRL, LANE_CFG0, LANE_CFG1, LANE_CTRL0, LN_BOT,
        LN_CFG0, LN_CFG1, LN_CFG2, LN_CFG3, LN_DCTRL, LN_HSTX, LN_LPRX, LN_LPTX, LN_PIN_SWAP,
        LN_TOP, PHY_SW_RESET, PLL_ALOG_OBSV_BUS_CTRL_1, PLL_ANALOG_CONTROLS_FOUR,
        PLL_ANALOG_CONTROLS_ONE, PLL_ANALOG_CONTROLS_THREE, PLL_ANALOG_CONTROLS_TWO,
        PLL_BAND_SEL_CAL_SETTINGS, PLL_BAND_SEL_CAL_SETTINGS_FOUR, PLL_BAND_SEL_CAL_SETTINGS_THREE,
        PLL_BAND_SEL_CAL_SETTINGS_TWO, PLL_BAND_SEL_CAL_TIMER_HIGH, PLL_BAND_SEL_CAL_TIMER_LOW,
        PLL_BAND_SEL_ICODE_HIGH, PLL_BAND_SEL_ICODE_LOW, PLL_BAND_SEL_IFILT, PLL_BAND_SEL_MAX,
        PLL_BAND_SEL_MIN, PLL_BAND_SEL_PFILT, PLL_BAND_SET_RATE_1, PLL_BIAS_CONTROL_1,
        PLL_BIAS_CONTROL_2, PLL_CALIBRATION_SETTINGS, PLL_CLOCK_INVERTERS, PLL_CMODE, PLL_CNTRL,
        PLL_COMMON_STATUS_ONE, PLL_CORE_INPUT_OVERRIDE, PLL_CORE_OVERRIDE, PLL_DEC_FRAC_MUXES,
        PLL_DECIMAL_DIV_START_1, PLL_DIGITAL_TIMERS, PLL_DIGITAL_TIMERS_TWO, PLL_DSM_DIVIDER,
        PLL_FASTLOCK_CONTROL, PLL_FASTLOCK_EN_BAND, PLL_FEEDBACK_DIVIDER,
        PLL_FL_INT_GAIN_PFILT_BAND_1, PLL_FRAC_DIV_START_HIGH_1, PLL_FRAC_DIV_START_LOW_1,
        PLL_FRAC_DIV_START_MID_1, PLL_FREQ_DETECT_SETTINGS_ONE, PLL_FREQ_TUNE_ACCUM_INIT_MUX,
        PLL_FREQ_UPDATE_CONTROL_OVERRIDES, PLL_GAIN, PLL_ICODE_HIGH, PLL_ICODE_LOW, PLL_IFILT,
        PLL_INT_GAIN_IFILT_BAND_1, PLL_INT_LOOP_CONTROLS, PLL_INT_LOOP_SETTINGS,
        PLL_INT_LOOP_SETTINGS_TWO, PLL_LOCK_DELAY, PLL_LOCK_MIN_DELAY, PLL_LOCK_OVERRIDE,
        PLL_LOCKDET, PLL_LOCKDET_RATE_1, PLL_MASH_CONTROL, PLL_OUTDIV, PLL_OUTDIV_RATE,
        PLL_PASS_OUT_OVERRIDE_ONE, PLL_PASS_OUT_OVERRIDE_TWO, PLL_PFILT, PLL_PROP_GAIN_RATE_1,
        PLL_RATE_CHANGE, PLL_SPARE_AND_JPC_OVERRIDES, PLL_SSC_CONTROL, PLL_SSC_DIV_ADJPER_LOW_1,
        PLL_SSC_DIV_PER_LOW_1, PLL_SSC_MUX_CONTROL, PLL_SSC_STEPSIZE_LOW_1, PLL_SYSTEM_MUXES,
        RBUF_CTRL, TIMING, VREG_CTRL,
    },
    update,
};
use core::time::Duration;
use dsi::handoff::Setup;
use hw::{
    Barrier, Diag, Fence, Field, Hal, Mmio, Reg,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Reference in Hz at the PLL input, before the prescaler.
pub const REF: u32 = 19_200_000;
const RATE: Error = Error::Invalid(Invalid::Rate);
/// Optional spread spectrum.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Spread {
    /// Modulation frequency in Hz.
    pub frequency: u32,
    /// Spread in parts per million.
    pub ppm: u16,
    /// Center spread instead of down spread.
    pub center: bool,
}
impl Spread {
    /// Period minus one, step and control for a feedback divider.
    /// linux: dsi_pll_calc_ssc, the same for the 10 nm and the 3 nm PLL.
    pub(crate) fn registers(self, fixed: u32) -> Result<(u16, u16, u8)> {
        if self.frequency == 0 || self.ppm == 0 {
            return Err(RATE);
        }
        let cycles = (REF + self.frequency / 2) / self.frequency / 2;
        let n = cycles - cycles % 3;
        if n == 0 || n > 65536 {
            return Err(RATE);
        }
        let step =
            (u64::from(fixed) * u64::from(self.ppm) * 3 / u64::from(n) + 500_000) / 1_000_000;
        if !(1..=65535).contains(&step) {
            return Err(RATE);
        }
        Ok(((n - 1) as u16, step as u16, 2 | u8::from(self.center)))
    }
}

/// Requested bit and pixel clocks in Hz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clocks {
    /// DSI lane rate.
    pub bit: u32,
    /// Pixel clock on the display interface.
    pub pixel: u32,
    /// Optional modulation.
    pub spread: Option<Spread>,
}

/// Clock divider and modulation registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// VCO target in Hz.
    pub vco: u32,
    /// VCO post-divider exponent.
    pub out: u8,
    /// Bit clock divisor.
    pub bit: u8,
    /// Pixel source selector.
    pub source: u8,
    /// Pixel divisor.
    pub pixel: u8,
    /// Decimal and 18-bit fractional divider.
    pub fixed: u32,
    /// Modulation period minus one.
    pub period: u16,
    /// Modulation step size.
    pub step: u16,
    /// Spread spectrum enables.
    pub control: u8,
}

/// Output rates in whole Hz. Byte and pixel feed separate DISP_CC roots.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rates {
    /// Oscillator before the power-of-two post-divider.
    pub vco: u32,
    /// High-speed lane clock.
    pub bit: u32,
    /// High-speed byte clock for the host.
    pub byte: u32,
    /// Source clock for the display interface.
    pub pixel: u32,
}

const MIN_VCO: u32 = 1_000_000_000;
const MAX_VCO: u32 = 3_500_000_000;
/// Decimal and 18-bit fractional feedback divider, rounded down.
pub(crate) const fn fixed(vco: u64) -> u32 {
    ((vco << 18) / (2 * REF as u64)) as u32
}

/// Inverse of the 18-bit fractional feedback multiplier, rounded down.
pub(crate) fn oscillator(value: u32) -> Result<u32> {
    if !(fixed(MIN_VCO.into())..=fixed(MAX_VCO.into())).contains(&value) {
        return Err(RATE);
    }
    Ok(((u64::from(value) * u64::from(2 * REF)) >> 18) as u32)
}

impl Rates {
    /// Byte-interface clock target for PHY v3. The display clock controller
    /// owns the read-only divider. linux: dsi_display_update_byte_intf_div.
    pub const fn byte_intf(self) -> u32 {
        self.byte / 2
    }
    // linux: dsi0pll_pclk_src_mux, dsi0pll_post_vco_div, dsi0pll_post_bit_div.
    pub(crate) fn decode(vco: u32, out: u8, bit: u8, source: u8, pixel: u8) -> Result<Self> {
        if out > 3 || !(1..=15).contains(&bit) || !(1..=15).contains(&pixel) {
            return Err(RATE);
        }
        let pre = vco >> out;
        let bit = pre / u32::from(bit);
        let parent = match source {
            0 => bit,
            1 => bit / 2,
            2 => pre,
            3 => pre / 4,
            _ => return Err(RATE),
        };
        Ok(Self {
            vco,
            bit,
            byte: bit / 8,
            pixel: parent / u32::from(pixel),
        })
    }
}

impl Plan {
    /// The nominal clock requests, before the PLL's fractional rounding.
    /// Pass these to a consumer negotiating clock rates.
    pub fn nominal(self) -> Result<Rates> {
        if !(MIN_VCO..=MAX_VCO).contains(&self.vco) {
            return Err(RATE);
        }
        Rates::decode(self.vco, self.out, self.bit, self.source, self.pixel)
    }
}

impl Clocks {
    /// Derive synchronous video clocks from the base link. The optional
    /// override is the per-lane D-PHY bit rate in Hz. A DSC active region
    /// needs fewer interface cycles, while blanking is unchanged.
    ///
    /// Both clocks must be integral and the lane rate byte-aligned.
    /// Check [Self::plan] separately for a realizable local PLL. Preserve
    /// this pair across a vertical-front-porch-only refresh change.
    /// linux: dsi_ctrl_update_link_freqs.
    pub fn video(link: &dsi::Link, override_hz: Option<u32>) -> Result<Self> {
        let active = link
            .active_clocks()
            .map_err(|_| Error::Invalid(Invalid::Link))?;
        let m = link.mode;
        if link.traffic == dsi::Traffic::Command || m.vrefresh() == 0 {
            return Err(RATE);
        }
        let lanes = u64::from(link.lanes);
        let bpp = u64::from(link.format.bpp());
        let total = u64::from(m.htotal - m.hdisplay + active);
        let aggregate = if let Some(bit) = override_hz {
            u64::from(bit) * lanes
        } else {
            (total * u64::from(m.vtotal) * u64::from(m.vrefresh()))
                .checked_mul(bpp)
                .ok_or(RATE)?
        };
        if aggregate == 0 || !aggregate.is_multiple_of(bpp) || !aggregate.is_multiple_of(8 * lanes)
        {
            return Err(RATE);
        }
        Ok(Self {
            bit: u32::try_from(aggregate / lanes).map_err(|_| RATE)?,
            pixel: u32::try_from(aggregate / bpp).map_err(|_| RATE)?,
            spread: None,
        })
    }

    /// Find a divider chain giving an exact nominal bit-to-pixel ratio.
    /// Quantization is below one VCO fractional step (147 Hz).
    pub fn plan(self) -> Result<Plan> {
        if self.bit == 0 || self.pixel == 0 {
            return Err(RATE);
        }
        let bit = u64::from(self.bit);
        for out in 0..4 {
            for b in 1..=15u8 {
                let pre = bit * u64::from(b);
                let freq = pre << out;
                if !(u64::from(MIN_VCO)..=u64::from(MAX_VCO)).contains(&freq) {
                    continue;
                }
                for (source, (rate, scale)) in [(bit, 1), (bit, 2), (pre, 1), (pre, 4)]
                    .into_iter()
                    .enumerate()
                {
                    let px = u64::from(self.pixel) * scale;
                    let d = rate / px;
                    if !(1..=15).contains(&d) || !rate.is_multiple_of(px) {
                        continue;
                    }
                    let fixed = fixed(freq);
                    let mut plan = Plan {
                        vco: freq as u32,
                        out,
                        bit: b,
                        source: source as u8,
                        pixel: d as u8,
                        fixed,
                        period: 0,
                        step: 0,
                        control: 0,
                    };
                    if let Some(s) = self.spread {
                        (plan.period, plan.step, plan.control) = s.registers(fixed)?;
                    }
                    return Ok(plan);
                }
            }
        }
        Err(RATE)
    }
}
fn program(m: &Setup<impl Mmio>, p: Plan) -> Result<()> {
    // Reset calibration and loop controls before replacing the feedback ratio.
    m.transient(PLL_CORE_INPUT_OVERRIDE, 0x10);
    for (r, v) in [
        (PLL_INT_LOOP_SETTINGS, 0x3f),
        (PLL_INT_LOOP_SETTINGS_TWO, 0),
        (PLL_ANALOG_CONTROLS_FOUR, 0),
        (PLL_INT_LOOP_CONTROLS, 0x80),
        (PLL_FREQ_UPDATE_CONTROL_OVERRIDES, 0),
        (PLL_BAND_SEL_CAL_TIMER_LOW, 0),
        (PLL_BAND_SEL_CAL_TIMER_HIGH, 2),
        (PLL_BAND_SEL_CAL_SETTINGS, 0x82),
        (PLL_BAND_SEL_MIN, 0),
        (PLL_BAND_SEL_MAX, 255),
        (PLL_BAND_SEL_PFILT, 0),
        (PLL_BAND_SEL_IFILT, 0),
        (PLL_BAND_SEL_CAL_SETTINGS_TWO, 0x25),
        (PLL_BAND_SEL_CAL_SETTINGS_FOUR, 0x4f),
        (PLL_BAND_SEL_ICODE_HIGH, 10),
        (PLL_BAND_SEL_ICODE_LOW, 0),
        (PLL_GAIN, 0x42),
        (PLL_ICODE_LOW, 0),
        (PLL_ICODE_HIGH, 0),
        (PLL_LOCKDET, 0x30),
        (PLL_FASTLOCK_CONTROL, 4),
        (PLL_PASS_OUT_OVERRIDE_ONE, 0),
        (PLL_PASS_OUT_OVERRIDE_TWO, 0),
        (PLL_RATE_CHANGE, 1),
        (PLL_DIGITAL_TIMERS, 8),
        (PLL_DEC_FRAC_MUXES, 0),
        (PLL_MASH_CONTROL, 3),
        (PLL_SSC_MUX_CONTROL, 0),
        (PLL_SSC_CONTROL, 0),
        (PLL_FASTLOCK_EN_BAND, 3),
        (PLL_FREQ_TUNE_ACCUM_INIT_MUX, 0),
        (PLL_LOCK_MIN_DELAY, 0x19),
        (PLL_SPARE_AND_JPC_OVERRIDES, 0),
        (PLL_BIAS_CONTROL_1, 0x40),
        (PLL_BIAS_CONTROL_2, 0x20),
        (PLL_ALOG_OBSV_BUS_CTRL_1, 0),
    ] {
        if r == PLL_SSC_CONTROL && p.control != 0 {
            m.transient(r, v);
        } else {
            m.set(r, 0xff, v)?;
        }
    }
    m.set(PLL_CORE_INPUT_OVERRIDE, 0xff, 0x12)?;
    m.set(PLL_DECIMAL_DIV_START_1, 0xff, p.fixed >> 18)?;
    m.set(PLL_FRAC_DIV_START_LOW_1, 0xff, p.fixed & 255)?;
    m.set(PLL_FRAC_DIV_START_MID_1, 0xff, (p.fixed >> 8) & 255)?;
    m.set(PLL_FRAC_DIV_START_HIGH_1, 3, (p.fixed >> 16) & 3)?;
    m.set(PLL_LOCKDET_RATE_1, 0xff, 64)?;
    m.set(PLL_LOCK_DELAY, 0xff, 6)?;
    m.set(PLL_CMODE, 0xff, 0x10)?;
    m.set(
        PLL_CLOCK_INVERTERS,
        0xff,
        if p.vco < 1_100_000_000 { 8 } else { 0 },
    )?;
    // Frequency-independent loop filter and calibration choices.
    for (r, v) in [
        (PLL_ANALOG_CONTROLS_ONE, 0x80),
        (PLL_ANALOG_CONTROLS_TWO, 3),
        (PLL_ANALOG_CONTROLS_THREE, 0),
        (PLL_DSM_DIVIDER, 0),
        (PLL_FEEDBACK_DIVIDER, 0x4e),
        (PLL_CALIBRATION_SETTINGS, 0x40),
        (PLL_BAND_SEL_CAL_SETTINGS_THREE, 0xba),
        (PLL_FREQ_DETECT_SETTINGS_ONE, 12),
        (PLL_OUTDIV, 0),
        (PLL_CORE_OVERRIDE, 0),
        (PLL_DIGITAL_TIMERS_TWO, 8),
        (PLL_PROP_GAIN_RATE_1, 8),
        (PLL_BAND_SET_RATE_1, 0xc0),
        (PLL_INT_GAIN_IFILT_BAND_1, 0xfa),
        (PLL_FL_INT_GAIN_PFILT_BAND_1, 0x4c),
        (PLL_LOCK_OVERRIDE, 0x80),
        (PLL_PFILT, 0x29),
        (PLL_IFILT, 0x3f),
    ] {
        m.set(r, 0xff, v)?;
    }
    if p.control != 0 {
        for (r, v) in [
            (PLL_SSC_STEPSIZE_LOW_1, p.step),
            (PLL_SSC_DIV_PER_LOW_1, p.period),
            (PLL_SSC_DIV_ADJPER_LOW_1, 2),
        ] {
            m.set(r, 0xff, u32::from(v & 255))?;
            m.set(r.at(1, 4), 0xff, u32::from(v >> 8))?;
        }
        m.set(PLL_SSC_CONTROL, 0xff, u32::from(p.control))?;
    }
    m.set(PLL_OUTDIV_RATE, 3, u32::from(p.out))?;
    Ok(())
}
/// Local PLL lifecycle, independent of lane power.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PllState {
    /// Clock gated, or no PLL request yet.
    Idle,
    /// Programming in progress. On cancellation, call [`Phy::unlock`].
    Locking,
    /// Lock and clock routing confirmed.
    Active,
    /// Shutdown in progress. Retry [`Phy::unlock`] before reuse.
    Stopping,
}
hw::staged! {
    PllState {
        Idle => Stopped,
        Locking => Configured,
        Active => Running,
        Stopping => Reset,
    }
}
impl PllState {
    pub(crate) const fn stable(self) -> bool {
        matches!(self, Self::Idle | Self::Active)
    }
}

fn feedback(pll: &impl Mmio) -> Result<u32> {
    Ok((read(pll, PLL_DECIMAL_DIV_START_1)? & 0xff) << 18
        | (read(pll, PLL_FRAC_DIV_START_HIGH_1)? & 3) << 16
        | (read(pll, PLL_FRAC_DIV_START_MID_1)? & 255) << 8
        | (read(pll, PLL_FRAC_DIV_START_LOW_1)? & 255))
}

/// Registers in front of the status words.
const SAVED: usize = PLL_COMMON_STATUS_ONE.offset / 4;
/// Settings of the lanes, in the order in which they go back.
const SINGLE: [Reg<u32>; 9] = [
    CLK_CFG0, CLK_CFG1, GLBL_CTRL, VREG_CTRL, LANE_CFG0, LANE_CFG1, LANE_CTRL0, CTRL2, CTRL0,
];
const LANE: [Reg<u32>; 11] = [
    LN_LPTX,
    LN_LPRX,
    LN_PIN_SWAP,
    LN_HSTX,
    LN_CFG0,
    LN_CFG1,
    LN_CFG2,
    LN_CFG3,
    LN_TOP,
    LN_BOT,
    LN_DCTRL,
];
const WIRES: usize = SINGLE.len() + 12 + 5 * LANE.len();
fn wires() -> impl Iterator<Item = Reg<u32>> {
    let timing = (0..12).map(|i| TIMING.at(i, 4));
    let lanes = (0..5).flat_map(|i| LANE.into_iter().map(move |r| r.at(i, 0x80)));
    SINGLE.into_iter().chain(timing).chain(lanes)
}
/// How long the reset of the PHY takes, and what comes after it. linux:
/// dsi_ctrl_hw_cmn_phy_sw_reset.
const RESET: [Duration; 2] = [ms(1), us(100)];
/// Settings while the bias is off or the PHY in reset, one byte for each
/// register.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Saved {
    pll: [u8; SAVED],
    wires: [u8; WIRES],
}
impl Saved {
    /// How many bytes it is.
    pub const BYTES: usize = SAVED + WIRES;
    /// For somebody who has to find it after a restart, when nobody else can say how the
    /// PLL was.
    pub fn bytes(&self) -> [u8; Self::BYTES] {
        let mut all = [0; Self::BYTES];
        all[..SAVED].copy_from_slice(&self.pll);
        all[SAVED..].copy_from_slice(&self.wires);
        all
    }
    /// What [Self::bytes] gave. Any others would be written as they are.
    pub fn from_bytes(all: &[u8; Self::BYTES]) -> Self {
        let mut saved = Self {
            pll: [0; SAVED],
            wires: [0; WIRES],
        };
        saved.pll.copy_from_slice(&all[..SAVED]);
        saved.wires.copy_from_slice(&all[SAVED..]);
        saved
    }
}

impl<M: Mmio> Phy<M> {
    /// Whether the local PLL clock path has been confirmed.
    pub const fn pll_state(&self) -> PllState {
        self.pll
    }
    /// Adopt a running local PLL and active D-PHY without programming
    /// either window. The caller supplies the same reference, lane map,
    /// timings, drive levels and requested rates used for the live path.
    /// Hold supplies, clocks and exclusive access throughout takeover.
    /// An external PLL or any mismatch leaves this PHY untouched.
    /// Drain the display and stop the host before [Self::unlock].
    pub fn adopt(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        pll: &impl Mmio,
        clocks: Clocks,
    ) -> Result<Plan> {
        if self.state != PhyState::Attached || self.pll != PllState::Idle || self.cfg.external {
            return Err(Error::Invalid(Invalid::State));
        }
        let p = clocks.plan()?;
        h.fence(Fence::Full);
        if read(&self.regs, PLL_CNTRL)? & 1 == 0 || !self.verify_clocks(pll, p)? {
            return Err(Error::Device(Fault::Clock));
        }
        self.verify_lanes()?;
        let live = Setup::Verify(pll);
        live.set(PLL_SYSTEM_MUXES, 0xff, 0xc0)?;
        program(&live, p)?;
        h.fence(Fence::Full);
        if read(&self.regs, PLL_CNTRL)? & 1 == 0 || !self.verify_clocks(pll, p)? {
            return Err(Error::Device(Fault::Clock));
        }
        enter(h, &mut self.pll, PllState::Active);
        enter(h, &mut self.state, PhyState::Enabled);
        Ok(p)
    }
    /// Read the local clock tree, including a running firmware setup.
    /// The result reflects fractional rounding before any spread modulation.
    /// Keep both register windows powered and serialize rate changes.
    pub fn clock_rates(&self, pll: &impl Mmio) -> Result<Rates> {
        if self.cfg.external || !self.pll.stable() {
            return Err(Error::Invalid(Invalid::State));
        }
        let m = &self.regs;
        let cfg1 = read(m, CLK_CFG1)?;
        if cfg1 & 0x24 != 32
            || read(m, PLL_CNTRL)? & 1 == 0
            || read(pll, PLL_COMMON_STATUS_ONE)? & 1 == 0
        {
            return Err(Error::Device(Fault::Clock));
        }
        let cfg0 = read(m, CLK_CFG0)? as u8;
        let out = read(pll, PLL_OUTDIV_RATE)? as u8 & 3;
        let vco = oscillator(feedback(pll)?)?;
        let rates = Rates::decode(vco, out, cfg0 & 15, cfg1 as u8 & 3, cfg0 >> 4)?;
        if read(pll, PLL_COMMON_STATUS_ONE)? & 1 == 0 {
            return Err(Error::Device(Fault::Clock));
        }
        Ok(rates)
    }
    fn verify_clocks(&self, pll: &impl Mmio, p: Plan) -> Result<bool> {
        let m = &self.regs;
        Ok(
            read(m, CLK_CFG0)? & 255 == u32::from(p.pixel) << 4 | u32::from(p.bit)
                && read(m, CLK_CFG1)? & 0x27 == u32::from(p.source) | 32
                && read(m, RBUF_CTRL)? & 1 != 0
                && read(pll, PLL_OUTDIV_RATE)? & 3 == u32::from(p.out)
                && feedback(pll)? == p.fixed
                && read(pll, PLL_COMMON_STATUS_ONE)? & 1 != 0,
        )
    }
    fn set_bias(&mut self, h: &(impl Hal + ?Sized), pll: &impl Mmio, on: bool) -> Result<()> {
        // linux: dsi_pll_{enable,disable}_pll_bias. The PHY supply
        // brackets PLL mux use, including across a cancelled lock.
        let m = &self.regs;
        let ctrl = read(m, CTRL0)? & !32;
        let mux = if on {
            m.write(CTRL0, ctrl | 32);
            0xc0
        } else {
            0
        };
        pll.write(PLL_SYSTEM_MUXES, mux);
        if !on {
            m.write(CTRL0, ctrl);
        }
        h.fence(Fence::Full);
        // Even a failed acknowledgement may represent a physical edge.
        let result = crate::verify(pll, PLL_SYSTEM_MUXES, 0xff, mux)
            .and_then(|()| crate::verify(m, CTRL0, 32, u32::from(on) << 5));
        self.bias.arm(h.now(), self.cfg.timeouts.bias);
        result
    }
    /// Program and lock the local PLL. The caller supplies its dedicated window.
    /// After interruption use [Self::unlock] to finish the bias interval
    /// before turning off the PLL.
    pub async fn lock<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        pll: &impl Mmio,
        clocks: Clocks,
    ) -> Result<Plan> {
        let m = &self.regs;
        let p = clocks.plan()?;
        if self.pll != PllState::Idle
            || !matches!(self.state, PhyState::Enabled | PhyState::Sleeping)
            || self.clamped
            || self.cfg.external
            || read(m, PLL_CNTRL)? & 1 != 0
        {
            return Err(Error::Invalid(Invalid::State));
        }
        read(pll, PLL_COMMON_STATUS_ONE)?;
        enter(h, &mut self.pll, PllState::Locking);
        // The settings are lost without it. linux: the PHY is enabled anew
        // before vco_10nm_prepare, which turns it on.
        self.set_bias(h, pll, true)?;
        self.bias.finish(h).await;
        program(&Setup::Program(pll), p)?;
        h.fence(Fence::Full);
        let m = &self.regs;
        m.write(CLK_CFG0, u32::from(p.pixel) << 4 | u32::from(p.bit));
        self.acquire(h, pll, Some(p.source)).await?;
        if !self.verify_clocks(pll, p)? {
            self.unlock(h, pll).await?;
            return Err(Error::Device(Fault::Clock));
        }
        enter(h, &mut self.pll, PllState::Active);
        Ok(p)
    }
    /// The settings of a running PLL and its lanes, also of a firmware setup
    /// that is not known. The PLL loses them in [Self::unlock], together with
    /// its bias.
    pub fn save(&self, pll: &impl Mmio) -> Result<Saved> {
        self.clock_rates(pll)?;
        let mut saved = Saved {
            pll: [0; SAVED],
            wires: [0; WIRES],
        };
        for (i, byte) in saved.pll.iter_mut().enumerate() {
            *byte = read(pll, PLL_ANALOG_CONTROLS_ONE.at(i, 4))? as u8;
        }
        for (byte, r) in saved.wires.iter_mut().zip(wires()) {
            *byte = read(&self.regs, r)? as u8;
        }
        Ok(saved)
    }
    /// Reset the PHY and give it the settings from [Self::save]. It needs this
    /// before [Self::relock] if its supply went down to retention meanwhile:
    /// all registers keep what they hold, but the PLL never locks again. The
    /// controller must be idle, and `link` is its window.
    pub async fn revive<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        link: &impl Mmio,
        saved: &Saved,
    ) -> Result<()> {
        if self.pll != PllState::Idle
            || self.state == PhyState::Failed
            || self.clamped
            || self.cfg.external
            || read(&self.regs, PLL_CNTRL)? & 1 != 0
        {
            return Err(Error::Invalid(Invalid::State));
        }
        // If this is interrupted the next one starts from here again.
        link.write(PHY_SW_RESET, 0x100_0001);
        h.fence(Fence::Full);
        wait::delay(h, RESET[0]).await;
        link.write(PHY_SW_RESET, 0);
        h.fence(Fence::Full);
        wait::delay(h, RESET[1]).await;
        let m = &self.regs;
        m.write(CTRL0, 0x60);
        for (byte, r) in saved.wires.iter().zip(wires()) {
            // The clock starts with the PLL.
            let gate = if r == CLK_CFG1 { 32 } else { 0 };
            m.write(r, u32::from(*byte) & !gate);
        }
        h.fence(Fence::Full);
        crate::verify(m, LANE_CTRL0, 0x1f, u32::from(saved.wires[6]))
    }
    /// Lock again after [Self::unlock] with settings from [Self::save]. The
    /// PHY supplies must have stayed on, since the dividers in its window are
    /// used as they are. The reference may have stopped meanwhile.
    pub async fn relock<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        pll: &impl Mmio,
        saved: &Saved,
    ) -> Result<Rates> {
        if self.pll != PllState::Idle
            || self.state == PhyState::Failed
            || self.clamped
            || self.cfg.external
            || read(&self.regs, PLL_CNTRL)? & 1 != 0
        {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.pll, PllState::Locking);
        self.set_bias(h, pll, true)?;
        self.bias.finish(h).await;
        for (i, byte) in saved.pll.iter().enumerate() {
            pll.write(PLL_ANALOG_CONTROLS_ONE.at(i, 4), u32::from(*byte));
        }
        self.acquire(h, pll, None).await?;
        enter(h, &mut self.pll, PllState::Active);
        match self.clock_rates(pll) {
            Ok(rates) => Ok(rates),
            Err(e) => {
                if !matches!(e, Error::Gone) {
                    self.unlock(h, pll).await?;
                }
                Err(e)
            }
        }
    }
    // linux: dsi_pll_enable. Leaves the PLL off if it does not lock.
    async fn acquire<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        pll: &impl Mmio,
        source: Option<u8>,
    ) -> Result<()> {
        let m = &self.regs;
        if let Some(source) = source {
            update(m, CLK_CFG1, 3, u32::from(source))?;
        }
        h.fence(Fence::Full);
        m.write(PLL_CNTRL, 1);
        h.fence(Fence::Full);
        if let Err(e) = wait::bit(
            h,
            Wait::Lock,
            pll,
            PLL_COMMON_STATUS_ONE,
            Field::bit(0),
            true,
            self.cfg.timeouts.lock,
        )
        .await
        {
            if !matches!(e, hw::Waited::Gone { .. }) {
                self.unlock(h, pll).await?;
            }
            return Err(e.into());
        }
        update(m, CLK_CFG1, 32, 32)?;
        m.write(RBUF_CTRL, 1);
        h.fence(Fence::Full);
        Ok(())
    }
    fn stopped(&self, pll: &impl Mmio) -> Result<bool> {
        let m = &self.regs;
        Ok(read(m, PLL_CNTRL)? & 1 == 0
            && read(m, CLK_CFG1)? & 32 == 0
            && read(m, RBUF_CTRL)? & 1 == 0
            && read(m, CTRL0)? & 32 == 0
            && read(pll, PLL_SYSTEM_MUXES)? as u8 == 0)
    }
    /// Gate the clock and remove PLL bias. Also valid during firmware handoff.
    /// Retry on cancellation with the same clock and register windows.
    pub async fn unlock(&mut self, h: &(impl Hal + ?Sized), pll: &impl Mmio) -> Result<()> {
        if self.clamped || self.pending_ulps() {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let m = &self.regs;
        if self.cfg.external {
            return Err(Error::Invalid(Invalid::State));
        }
        let stopping = self.pll == PllState::Stopping && self.bias.pending();
        self.bias.finish(h).await;
        if !stopping || !self.stopped(pll)? {
            enter(h, &mut self.pll, PllState::Stopping);
            update(m, CLK_CFG1, 32, 0)?;
            m.write(PLL_CNTRL, 0);
            m.write(RBUF_CTRL, 0);
            self.set_bias(h, pll, false)?;
            self.bias.finish(h).await;
        }
        h.fence(Fence::Full);
        read(pll, PLL_COMMON_STATUS_ONE)?;
        if !self.stopped(pll)? {
            return Err(Error::Device(Fault::Pll));
        }
        enter(h, &mut self.pll, PllState::Idle);
        Ok(())
    }
}
