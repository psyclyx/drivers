//! 3 nm DSI PLL. linux: dsi_pll_3nm.c.
#[allow(clippy::wildcard_imports, reason = "every register of the map")]
use super::regs::*;
use super::{Phy, STATE};
use crate::{
    Error, Fault, Invalid, PhyState, PllState, Result, Wait,
    pll::{REF, Spread},
    read, update, verify,
};
use hw::{Fence, Field, Hal, Mmio, Reg, lifecycle::enter, wait};

const RATE: Error = Error::Invalid(Invalid::Rate);

/// Lane rate and the packet format it carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clocks {
    /// Lane rate in bits per second, a multiple of eight.
    pub bit: u32,
    /// Bits per pixel of the format on the link. A compressed stream counts
    /// as its source, 30 with ten bits per component.
    pub bpp: u8,
    /// Data lanes.
    pub lanes: u8,
    /// Optional modulation.
    pub spread: Option<Spread>,
}

/// Dividers behind the oscillator and its modulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// Oscillator in Hz.
    pub vco: u64,
    /// Exponent of the divider in the PLL.
    pub out: u8,
    /// Divider in the PHY.
    pub bit: u8,
    /// Dividers of the pixel clock.
    pub pixel: Pixel,
    /// Decimal and 18-bit fractional feedback divider.
    pub fixed: u32,
    /// Modulation period minus one, step and control.
    pub spread: Option<(u16, u16, u8)>,
}
/// How the pixel clock comes from the bit clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pixel {
    /// 0 for the bit clock, 1 for half of it.
    pub source: u8,
    /// Divider in the PHY.
    pub divider: u8,
    /// What the pixel clock generator of DISP_CC has to multiply and divide
    /// by, `[1, 1]` for most formats.
    pub ratio: [u8; 2],
}
/// Rates in Hz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rates {
    /// Oscillator.
    pub vco: u64,
    /// Lane rate.
    pub bit: u32,
    /// Byte clock at the input of DISP_CC.
    pub byte: u32,
    /// Pixel clock at the input of DISP_CC, before [`Pixel::ratio`].
    pub pixel: u32,
}

/// Highest rate of an entry, exponent of the PLL divider and the PHY divider.
/// linux: pll_3nm_dphy_lb, and the last of pll_3nm_dphy_hb. The others of that
/// are below 1.5 GHz, where linux never looks into it.
const DIVIDERS: [(u32, u8, u8); 20] = [
    (30_000_000, 1, 11),
    (33_330_000, 2, 5),
    (37_500_000, 1, 9),
    (40_000_000, 3, 2),
    (42_860_000, 0, 15),
    (46_150_000, 1, 7),
    (50_000_000, 0, 13),
    (54_550_000, 2, 3),
    (60_000_000, 0, 11),
    (66_670_000, 1, 5),
    (75_000_000, 0, 9),
    (85_710_000, 3, 1),
    (100_000_000, 0, 7),
    (120_000_000, 1, 3),
    (150_000_000, 0, 5),
    (200_000_000, 2, 1),
    (300_000_000, 0, 3),
    (600_000_000, 1, 1),
    (1_500_000_000, 0, 1),
    (u32::MAX, 0, 1),
];
const MIN: u32 = 27_270_000;

/// linux: dsi_pll_calc_dsiclk_sel and dsi_pll_calc_dphy_pclk_div. Nothing if
/// the rounding there would give another rate.
pub(super) fn pixel(bpp: u8, lanes: u8) -> Option<Pixel> {
    if !(1..=4).contains(&lanes) {
        return None;
    }
    let ratio = match (bpp, lanes) {
        (30, 4) => [2, 3],
        (18, 2) => [2, 9],
        (18, 4) => [4, 9],
        (16, 3) => [3, 8],
        _ => [1, 1],
    };
    let source = u8::from(!matches!((bpp, lanes), (30, 2 | 4) | (3, 3..)));
    let top = u32::from(bpp) * u32::from(ratio[0]);
    let bottom = (1 + u32::from(source)) * u32::from(lanes) * u32::from(ratio[1]);
    let divider = top / bottom;
    ((1..=15).contains(&divider) && divider * bottom == top).then_some(Pixel {
        source,
        divider: divider as u8,
        ratio,
    })
}

impl Clocks {
    /// The dividers linux selects for this rate.
    pub fn plan(self) -> Result<Plan> {
        if self.bit < MIN || !self.bit.is_multiple_of(8) {
            return Err(RATE);
        }
        let pixel = pixel(self.bpp, self.lanes).ok_or(RATE)?;
        let (_, out, bit) = DIVIDERS
            .into_iter()
            .find(|(max, ..)| self.bit <= *max)
            .ok_or(RATE)?;
        let vco = (u64::from(self.bit) * u64::from(bit)) << out;
        let fixed = ((vco << 18) / (2 * u64::from(REF))) as u32;
        let spread = match self.spread {
            Some(s) => Some(s.registers(fixed)?),
            None => None,
        };
        Ok(Plan {
            vco,
            out,
            bit,
            pixel,
            fixed,
            spread,
        })
    }
}
impl Plan {
    /// The clocks before the rounding of the feedback divider.
    pub fn nominal(self) -> Rates {
        rates(
            self.vco,
            self.out,
            self.bit,
            self.pixel.source,
            self.pixel.divider,
        )
    }
}
fn rates(vco: u64, out: u8, bit: u8, source: u8, pixel: u8) -> Rates {
    let bit = ((vco >> out) / u64::from(bit.max(1))) as u32;
    Rates {
        vco,
        bit,
        byte: bit / 8,
        pixel: (bit >> source) / u32::from(pixel.max(1)),
    }
}

/// linux: dsi_pll_init_val, with its status registers too.
const INIT: &[(Reg<u32>, u8)] = &[
    (PLL_ANALOG_CONTROLS_ONE, 0x00),
    (PLL_INT_LOOP_SETTINGS, 0x3f),
    (PLL_INT_LOOP_SETTINGS_TWO, 0x00),
    (PLL_ANALOG_CONTROLS_FOUR, 0x00),
    (PLL_INT_LOOP_CONTROLS, 0x80),
    (PLL_SYSTEM_MUXES, 0x00),
    (PLL_FREQ_UPDATE_CONTROL_OVERRIDES, 0x00),
    (PLL_CMODE, 0x10),
    (PLL_PSM_CTRL, 0x20),
    (PLL_RSM_CTRL, 0x10),
    (PLL_VCO_TUNE_MAP, 0x02),
    (PLL_PLL_CNTRL, 0x1c),
    (PLL_BAND_SEL_CAL_TIMER_LOW, 0x00),
    (PLL_BAND_SEL_CAL_TIMER_HIGH, 0x02),
    (PLL_BAND_SEL_CAL_SETTINGS, 0x20),
    (PLL_BAND_SEL_MIN, 0x00),
    (PLL_BAND_SEL_MAX, 0xff),
    (PLL_BAND_SEL_PFILT, 0x00),
    (PLL_BAND_SEL_IFILT, 0x0a),
    (PLL_BAND_SEL_CAL_SETTINGS_TWO, 0x25),
    (PLL_BAND_SEL_CAL_SETTINGS_THREE, 0xba),
    (PLL_BAND_SEL_CAL_SETTINGS_FOUR, 0x4f),
    (PLL_BAND_SEL_ICODE_HIGH, 0x0a),
    (PLL_BAND_SEL_ICODE_LOW, 0x00),
    (PLL_FREQ_DETECT_SETTINGS_ONE, 0x0c),
    (PLL_FREQ_DETECT_THRESH, 0x20),
    (PLL_FREQ_DET_REFCLK_HIGH, 0x00),
    (PLL_FREQ_DET_REFCLK_LOW, 0xff),
    (PLL_FREQ_DET_PLLCLK_HIGH, 0x10),
    (PLL_FREQ_DET_PLLCLK_LOW, 0x46),
    (PLL_PLL_GAIN, 0x54),
    (PLL_ICODE_LOW, 0x00),
    (PLL_ICODE_HIGH, 0x00),
    (PLL_LOCKDET, 0x40),
    (PLL_FASTLOCK_CONTROL, 0x04),
    (PLL_PASS_OUT_OVERRIDE_ONE, 0x00),
    (PLL_PASS_OUT_OVERRIDE_TWO, 0x00),
    (PLL_CORE_OVERRIDE, 0x00),
    (PLL_CORE_INPUT_OVERRIDE, 0x10),
    (PLL_RATE_CHANGE, 0x00),
    (PLL_PLL_DIGITAL_TIMERS, 0x08),
    (PLL_PLL_DIGITAL_TIMERS_TWO, 0x08),
    (PLL_DEC_FRAC_MUXES, 0x00),
    (PLL_MASH_CONTROL, 0x03),
    (PLL_SSC_STEPSIZE_LOW, 0x00),
    (PLL_SSC_STEPSIZE_HIGH, 0x00),
    (PLL_SSC_DIV_PER_LOW, 0x00),
    (PLL_SSC_DIV_PER_HIGH, 0x00),
    (PLL_SSC_ADJPER_LOW, 0x00),
    (PLL_SSC_ADJPER_HIGH, 0x00),
    (PLL_SSC_MUX_CONTROL, 0x00),
    (PLL_SSC_STEPSIZE_LOW_1, 0x00),
    (PLL_SSC_STEPSIZE_HIGH_1, 0x00),
    (PLL_SSC_DIV_PER_LOW_1, 0x00),
    (PLL_SSC_DIV_PER_HIGH_1, 0x00),
    (PLL_SSC_ADJPER_LOW_1, 0x00),
    (PLL_SSC_ADJPER_HIGH_1, 0x00),
    (PLL_SSC_STEPSIZE_LOW_2, 0x00),
    (PLL_SSC_STEPSIZE_HIGH_2, 0x00),
    (PLL_SSC_DIV_PER_LOW_2, 0x00),
    (PLL_SSC_DIV_PER_HIGH_2, 0x00),
    (PLL_SSC_ADJPER_LOW_2, 0x00),
    (PLL_SSC_ADJPER_HIGH_2, 0x00),
    (PLL_SSC_CONTROL, 0x00),
    (PLL_PLL_OUTDIV_RATE, 0x00),
    (PLL_PLL_LOCKDET_RATE_1, 0x40),
    (PLL_PLL_LOCKDET_RATE_2, 0x40),
    (PLL_PLL_PROP_GAIN_RATE_1, 0x0c),
    (PLL_PLL_PROP_GAIN_RATE_2, 0x0a),
    (PLL_PLL_BAND_SEL_RATE_1, 0xc0),
    (PLL_PLL_BAND_SEL_RATE_2, 0x00),
    (PLL_PLL_INT_GAIN_IFILT_BAND_1, 0x54),
    (PLL_PLL_INT_GAIN_IFILT_BAND_2, 0x54),
    (PLL_PLL_FL_INT_GAIN_PFILT_BAND_1, 0x4c),
    (PLL_PLL_FL_INT_GAIN_PFILT_BAND_2, 0x4c),
    (PLL_PLL_FASTLOCK_EN_BAND, 0x03),
    (PLL_FREQ_TUNE_ACCUM_INIT_MID, 0x00),
    (PLL_FREQ_TUNE_ACCUM_INIT_HIGH, 0x00),
    (PLL_FREQ_TUNE_ACCUM_INIT_MUX, 0x00),
    (PLL_PLL_LOCK_OVERRIDE, 0x80),
    (PLL_PLL_LOCK_DELAY, 0x06),
    (PLL_PLL_LOCK_MIN_DELAY, 0x19),
    (PLL_CLOCK_INVERTERS, 0x00),
    (PLL_SPARE_AND_JPC_OVERRIDES, 0x00),
    (PLL_BIAS_CONTROL_1, 0x40),
    (PLL_BIAS_CONTROL_2, 0x20),
    (PLL_ALOG_OBSV_BUS_CTRL_1, 0x00),
    (PLL_COMMON_STATUS_ONE, 0x00),
    (PLL_COMMON_STATUS_TWO, 0x00),
    (PLL_BAND_SEL_CAL, 0x00),
    (PLL_ICODE_ACCUM_STATUS_LOW, 0x00),
    (PLL_ICODE_ACCUM_STATUS_HIGH, 0x00),
    (PLL_FD_OUT_LOW, 0x00),
    (PLL_FD_OUT_HIGH, 0x00),
    (PLL_ALOG_OBSV_BUS_STATUS_1, 0x00),
    (PLL_PLL_MISC_CONFIG, 0x00),
    (PLL_FLL_CONFIG, 0x02),
    (PLL_FLL_FREQ_ACQ_TIME, 0x11),
    (PLL_FLL_CODE0, 0x00),
    (PLL_FLL_CODE1, 0x00),
    (PLL_FLL_GAIN0, 0x80),
    (PLL_FLL_GAIN1, 0x00),
    (PLL_SW_RESET, 0x00),
    (PLL_FAST_PWRUP, 0x00),
    (PLL_LOCKTIME0, 0x00),
    (PLL_LOCKTIME1, 0x00),
    (PLL_DEBUG_BUS_SEL, 0x00),
    (PLL_DEBUG_BUS0, 0x00),
    (PLL_DEBUG_BUS1, 0x00),
    (PLL_DEBUG_BUS2, 0x00),
    (PLL_DEBUG_BUS3, 0x00),
    (PLL_ANALOG_FLL_CONTROL_OVERRIDES, 0x00),
    (PLL_VCO_CONFIG, 0x00),
    (PLL_VCO_CAL_CODE1_MODE0_STATUS, 0x00),
    (PLL_VCO_CAL_CODE1_MODE1_STATUS, 0x00),
    (PLL_RESET_SM_STATUS, 0x00),
    (PLL_TDC_OFFSET, 0x00),
    (PLL_PS3_PWRDOWN_CONTROLS, 0x1d),
    (PLL_PS4_PWRDOWN_CONTROLS, 0x1c),
    (PLL_PLL_RST_CONTROLS, 0xff),
    (PLL_GEAR_BAND_SELECT_CONTROLS, 0x22),
    (PLL_PSM_CLK_CONTROLS, 0x09),
    (PLL_SYSTEM_MUXES_2, 0x00),
    (PLL_VCO_CONFIG_1, 0x00),
    (PLL_VCO_CONFIG_2, 0x00),
    (PLL_CLOCK_INVERTERS_1, 0x40),
    (PLL_CLOCK_INVERTERS_2, 0x00),
    (PLL_CMODE_1, 0x10),
    (PLL_CMODE_2, 0x10),
    (PLL_ANALOG_CONTROLS_FIVE_2, 0x03),
];

// linux: dsi_pll_calc_dec_frac.
const fn inverters(vco: u64) -> u32 {
    match vco {
        0..163_000_000
        | 175_000_000..325_000_000
        | 350_000_000..650_000_000
        | 700_000_000..1_300_000_000 => 0xa0,
        1_300_000_000..2_500_000_000
        | 163_000_000..175_000_000
        | 325_000_000..350_000_000
        | 650_000_000..700_000_000 => 0x20,
        2_500_000_000..4_000_000_000 => 0,
        _ => 0x40,
    }
}
// linux: dsi_pll_commit, dsi_pll_config_hzindep_reg, dsi_pll_ssc_commit.
fn program(m: &impl Mmio, p: Plan) {
    for (r, v) in [
        (PLL_CORE_INPUT_OVERRIDE, 0x12),
        (PLL_DECIMAL_DIV_START_1, p.fixed >> 18),
        (PLL_FRAC_DIV_START_LOW_1, p.fixed & 255),
        (PLL_FRAC_DIV_START_MID_1, (p.fixed >> 8) & 255),
        (PLL_FRAC_DIV_START_HIGH_1, (p.fixed >> 16) & 3),
        (PLL_PLL_LOCKDET_RATE_1, 64),
        (PLL_PLL_LOCK_DELAY, 6),
        (PLL_CMODE_1, 0x10),
        (PLL_CLOCK_INVERTERS_1, inverters(p.vco)),
        (
            PLL_ANALOG_CONTROLS_FIVE_1,
            if p.vco < 3_100_000_000 { 1 } else { 3 },
        ),
        (PLL_VCO_CONFIG_1, if p.vco < 1_557_000_000 { 8 } else { 1 }),
        (PLL_ANALOG_CONTROLS_FIVE, 1),
        (PLL_ANALOG_CONTROLS_TWO, 3),
        (PLL_ANALOG_CONTROLS_THREE, 0),
        (PLL_DSM_DIVIDER, 0),
        (PLL_FEEDBACK_DIVIDER, 0x4e),
        (PLL_CALIBRATION_SETTINGS, 0x40),
        (PLL_BAND_SEL_CAL_SETTINGS_THREE, 0xba),
        (PLL_FREQ_DETECT_SETTINGS_ONE, 0x0c),
        (PLL_OUTDIV, 0),
        (PLL_CORE_OVERRIDE, 0),
        (PLL_PLL_DIGITAL_TIMERS_TWO, 8),
        (PLL_PLL_PROP_GAIN_RATE_1, 0x0a),
        (PLL_PLL_BAND_SEL_RATE_1, 0xc0),
        (PLL_PLL_INT_GAIN_IFILT_BAND_1, 0x84),
        (PLL_PLL_INT_GAIN_IFILT_BAND_1, 0x82),
        (PLL_PLL_FL_INT_GAIN_PFILT_BAND_1, 0x4c),
        (PLL_PLL_LOCK_OVERRIDE, 0x80),
        (PLL_PFILT, 0x29),
        (PLL_PFILT, 0x2f),
        (PLL_IFILT, 0x2a),
        (PLL_IFILT, 0x3f),
        (PLL_PERF_OPTIMIZE, 0x22),
    ] {
        m.write(r, v);
    }
    if let Some((period, step, control)) = p.spread {
        for (r, v) in [
            (PLL_SSC_STEPSIZE_LOW_1, step & 255),
            (PLL_SSC_STEPSIZE_HIGH_1, step >> 8),
            (PLL_SSC_DIV_PER_LOW_1, period & 255),
            (PLL_SSC_DIV_PER_HIGH_1, period >> 8),
            (PLL_SSC_ADJPER_LOW_1, 2),
            (PLL_SSC_ADJPER_HIGH_1, 0),
            (PLL_SSC_CONTROL, u16::from(control)),
        ] {
            m.write(r, u32::from(v));
        }
    }
}
fn feedback(pll: &impl Mmio) -> Result<u32> {
    Ok((read(pll, PLL_DECIMAL_DIV_START_1)? & 0xff) << 18
        | (read(pll, PLL_FRAC_DIV_START_HIGH_1)? & 3) << 16
        | (read(pll, PLL_FRAC_DIV_START_MID_1)? & 255) << 8
        | (read(pll, PLL_FRAC_DIV_START_LOW_1)? & 255))
}

impl<M: Mmio> Phy<M> {
    // linux: dsi_pll_enable_pll_bias, dsi_pll_disable_pll_bias.
    fn set_bias(&mut self, h: &(impl Hal + ?Sized), pll: &impl Mmio, on: bool) -> Result<()> {
        let m = &self.regs;
        let ctrl = read(m, CTRL_0)? & !32;
        let mux = if on { 0xc0 } else { 0 };
        if on {
            m.write(CTRL_0, ctrl | 32);
        }
        pll.write(PLL_SYSTEM_MUXES, mux);
        if !on {
            m.write(CTRL_0, ctrl);
        }
        h.fence(Fence::Full);
        let result = if on {
            verify(pll, PLL_SYSTEM_MUXES, 0xff, mux)
        } else {
            Ok(())
        };
        let result = result.and_then(|()| verify(m, CTRL_0, 32, u32::from(on) << 5));
        self.bias.arm(h.now(), self.cfg.timeouts.common.bias);
        result
    }
    /// Reset, program and lock the PLL. Afterwards turn on the link clocks of
    /// DISP_CC and call [`Self::resync`]. After an interruption call
    /// [`Self::unlock`]. A PLL that does not lock is off again on return.
    pub async fn lock<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        pll: &impl Mmio,
        clocks: Clocks,
    ) -> Result<Plan> {
        let p = clocks.plan()?;
        if clocks.bit != self.cfg.bit || clocks.lanes != self.cfg.count {
            return Err(RATE);
        }
        let m = &self.regs;
        if self.pll != PllState::Idle
            || !matches!(self.state, PhyState::Enabled | PhyState::Sleeping)
            || self.clamped
            || read(m, PLL_CNTRL)? & 1 != 0
        {
            return Err(STATE);
        }
        enter(h, &mut self.pll, PllState::Locking);
        // linux: dsi_pll_3nm_trigger_resets_pre_enable.
        for (r, on) in [(GLBL_DIGTOP_SPARE4, 1), (CTRL_1, 0x80)] {
            for v in [on, 0] {
                m.write(r, v);
                h.fence(Fence::Full);
            }
        }
        self.set_bias(h, pll, true)?;
        self.bias.finish(h).await;
        for (r, v) in INIT {
            pll.write(*r, u32::from(*v));
        }
        let m = &self.regs;
        pll.write(PLL_PLL_OUTDIV_RATE, u32::from(p.out));
        update(m, CLK_CFG0, 0x0f, u32::from(p.bit))?;
        update(m, CLK_CFG1, 3, u32::from(p.pixel.source))?;
        update(m, CLK_CFG0, 0xf0, u32::from(p.pixel.divider) << 4)?;
        program(pll, p);
        h.fence(Fence::Full);
        m.write(PLL_CNTRL, 1);
        h.fence(Fence::Full);
        let lock = self.cfg.timeouts.common.lock;
        let locked = Field::bit(0);
        if let Err(e) = wait::bit(
            h,
            Wait::Lock,
            pll,
            PLL_COMMON_STATUS_ONE,
            locked,
            true,
            lock,
        )
        .await
        {
            if !matches!(e, hw::Waited::Gone { .. }) {
                self.unlock(h, pll).await?;
            }
            return Err(e.into());
        }
        // linux: dsi_pll_enable_global_clk. The forced selection stays until
        // the resync.
        m.write(CTRL_3, 4);
        update(m, CLK_CFG1, 0x30, 0x30)?;
        h.fence(Fence::Full);
        let cfg0 = u32::from(p.pixel.divider) << 4 | u32::from(p.bit);
        if read(m, CLK_CFG0)? & 255 != cfg0
            || read(m, CLK_CFG1)? & 0x37 != 0x30 | u32::from(p.pixel.source)
            || read(pll, PLL_PLL_OUTDIV_RATE)? & 3 != u32::from(p.out)
            || feedback(pll)? != p.fixed
            || read(pll, PLL_COMMON_STATUS_ONE)? & 1 == 0
        {
            self.unlock(h, pll).await?;
            return Err(Error::Device(Fault::Clock));
        }
        enter(h, &mut self.pll, PllState::Active);
        Ok(p)
    }
    /// Read the running clock tree, also one from the firmware. The modulation
    /// is not in the result.
    pub fn clock_rates(&self, pll: &impl Mmio) -> Result<Rates> {
        if !self.pll.stable() {
            return Err(STATE);
        }
        let m = &self.regs;
        let cfg1 = read(m, CLK_CFG1)?;
        let cfg0 = read(m, CLK_CFG0)? as u8;
        if cfg1 & 0x26 != 0x20
            || cfg0.is_multiple_of(16)
            || cfg0 >> 4 == 0
            || read(m, PLL_CNTRL)? & 1 == 0
            || read(pll, PLL_COMMON_STATUS_ONE)? & 1 == 0
        {
            return Err(Error::Device(Fault::Clock));
        }
        let out = read(pll, PLL_PLL_OUTDIV_RATE)? as u8 & 3;
        let vco = (u64::from(feedback(pll)?) * 2 * u64::from(REF)) >> 18;
        if vco >> out > u64::from(u32::MAX) {
            return Err(RATE);
        }
        Ok(rates(vco, out, cfg0 & 15, cfg1 as u8 & 1, cfg0 >> 4))
    }
    /// Gate the clock, stop the PLL and remove its bias. Also for a PLL that
    /// the firmware left on. Repeat it after a cancellation.
    /// linux: dsi_pll_3nm_disable.
    pub async fn unlock(&mut self, h: &(impl Hal + ?Sized), pll: &impl Mmio) -> Result<()> {
        if self.clamped || self.pending_ulps() {
            return Err(Error::Invalid(Invalid::Busy));
        }
        self.bias.finish(h).await;
        enter(h, &mut self.pll, PllState::Stopping);
        let m = &self.regs;
        update(m, CLK_CFG1, 0x30, 0)?;
        m.write(PLL_CNTRL, 0);
        m.write(RBUF_CTRL, 0);
        self.set_bias(h, pll, false)?;
        self.bias.finish(h).await;
        let m = &self.regs;
        if read(m, PLL_CNTRL)? & 1 != 0 || read(m, CLK_CFG1)? & 0x20 != 0 {
            return Err(Error::Device(Fault::Pll));
        }
        enter(h, &mut self.pll, PllState::Idle);
        Ok(())
    }
}
