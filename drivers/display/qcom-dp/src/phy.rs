//! Display half of the version 8 combo PHY with its 3 nm PLL.
//!
//! linux: dp_pll_3nm.c, dp_catalog_v420.c and dp_catalog.c.
use crate::{
    Config, Error, Lanes, Rate, Result, Timeouts, Unsupported, Wait,
    ctrl::{change, read},
    regs::{
        self, DP_PHY_AUX_CFG, DP_PHY_AUX_INTERRUPT_CLEAR, DP_PHY_AUX_INTERRUPT_MASK,
        DP_PHY_AUX_INTERRUPT_STATUS, DP_PHY_CFG, DP_PHY_CFG_1, DP_PHY_MODE, DP_PHY_PD_CTL,
        DP_PHY_REVISION_ID, DP_PHY_SPARE0, DP_PHY_STATUS, DP_PHY_TX0_TX1_LANE_CTL,
        DP_PHY_TX2_TX3_LANE_CTL, DP_PHY_VCO_DIV, DP_TRAN_DRVR_EMP_EN, DP_TX_INTERFACE_MODE, PAIR,
        QSERDES_COM_BG_TIMER, QSERDES_COM_BIAS_EN_CLKBUFLR_EN,
        QSERDES_COM_BIN_VCOCAL_CMP_CODE1_MODE0, QSERDES_COM_BIN_VCOCAL_CMP_CODE2_MODE0,
        QSERDES_COM_C_READY_STATUS, QSERDES_COM_CLK_ENABLE1, QSERDES_COM_CLK_SEL,
        QSERDES_COM_CMN_CONFIG_1, QSERDES_COM_CMN_STATUS, QSERDES_COM_CORE_CLK_EN,
        QSERDES_COM_CORECLK_DIV_MODE0, QSERDES_COM_CP_CTRL_MODE0, QSERDES_COM_DEC_START_MODE0,
        QSERDES_COM_DIV_FRAC_START1_MODE0, QSERDES_COM_DIV_FRAC_START2_MODE0,
        QSERDES_COM_DIV_FRAC_START3_MODE0, QSERDES_COM_HSCLK_SEL_1,
        QSERDES_COM_INTEGLOOP_GAIN0_MODE0, QSERDES_COM_INTEGLOOP_GAIN1_MODE0,
        QSERDES_COM_LOCK_CMP_EN, QSERDES_COM_LOCK_CMP1_MODE0, QSERDES_COM_LOCK_CMP2_MODE0,
        QSERDES_COM_PLL_CCTRL_MODE0, QSERDES_COM_PLL_IVCO, QSERDES_COM_PLL_RCTRL_MODE0,
        QSERDES_COM_RESETSM_CNTRL, QSERDES_COM_SVS_MODE_CLK_SEL, QSERDES_COM_SYS_CLK_CTRL,
        QSERDES_COM_SYSCLK_BUF_ENABLE, QSERDES_COM_SYSCLK_EN_SEL, QSERDES_COM_VCO_TUNE_CTRL,
        QSERDES_COM_VCO_TUNE_MAP, TXN_CLKBUF_ENABLE, TXN_HIGHZ_DRVR_EN, TXN_INTERFACE_SELECT,
        TXN_PARRATE_REC_DETECT_IDLE_EN, TXN_PRE_STALL_LDO_BOOST_EN, TXN_RES_CODE_LANE_OFFSET_RX,
        TXN_RES_CODE_LANE_OFFSET_TX, TXN_RESET_TSYNC_EN, TXN_TRANSCEIVER_BIAS_EN, TXN_TX_BAND,
        TXN_TX_DRV_LVL, TXN_TX_EMP_POST1_LVL, TXN_TX_POL_INV,
    },
};
use dp::Drive;
use hw::{Bound, Diag, Mmio, Reg, Sleep, wait};

/// Voltage swing and pre-emphasis codes, by swing times four plus
/// pre-emphasis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Levels {
    /// Code of each swing.
    pub swing: [u8; 16],
    /// Code of each pre-emphasis.
    pub pre: [u8; 16],
}
/// Code of a combination that the PHY cannot drive.
const NONE: u8 = 0xff;
impl Levels {
    /// 1.62 and 2.7 Gbit/s on the canoe platform.
    /// linux: qcom,hbr-rbr-voltage-swing and qcom,hbr-rbr-pre-emphasis.
    pub const CANOE_LOW: Self = Self {
        swing: [
            0x27, 0x2f, 0x36, 0x3f, 0x31, 0x3e, 0x3f, NONE, 0x38, 0x3f, NONE, NONE, 0x3f, NONE,
            NONE, NONE,
        ],
        pre: [
            0x20, 0x2d, 0x34, 0x3a, 0x20, 0x2e, 0x35, NONE, 0x20, 0x2e, NONE, NONE, 0x22, NONE,
            NONE, NONE,
        ],
    };
    /// 5.4 and 8.1 Gbit/s on the canoe platform.
    /// linux: qcom,hbr2-3-voltage-swing and qcom,hbr2-3-pre-emphasis.
    pub const CANOE_HIGH: Self = Self {
        swing: [
            0x22, 0x32, 0x36, 0x3a, 0x29, 0x39, 0x3f, NONE, 0x30, 0x3f, NONE, NONE, 0x3f, NONE,
            NONE, NONE,
        ],
        pre: [
            0x20, 0x2c, 0x35, 0x3b, 0x22, 0x2e, 0x36, NONE, 0x22, 0x31, NONE, NONE, 0x24, NONE,
            NONE, NONE,
        ],
    };
    /// Codes of one drive setting. Bit 5 selects the register values.
    /// linux: dp_catalog_ctrl_update_vx_px_v420.
    #[must_use]
    pub const fn codes(&self, drive: Drive) -> Option<(u32, u32)> {
        let i = (drive.swing() * 4 + drive.pre()) as usize;
        let (swing, pre) = (self.swing[i], self.pre[i]);
        if swing | 0x20 == NONE || pre | 0x20 == NONE {
            None
        } else {
            Some((swing as u32 | 0x20, pre as u32 | 0x20))
        }
    }
}

/// linux: pll_params_v1. Equal columns are written as constants.
struct Params {
    hsclk: u32,
    lock_en: u32,
    divider: u32,
    dec: u32,
    fraction: [u32; 2],
    lock: [u32; 2],
    calibration: [u32; 2],
}
const fn params(rate: Rate) -> Params {
    match rate {
        Rate::Rbr => Params {
            hsclk: 5,
            lock_en: 4,
            divider: 1,
            dec: 0x34,
            fraction: [0xc0, 0x0b],
            lock: [0x37, 0x04],
            calibration: [0x71, 0x0c],
        },
        Rate::Hbr => Params {
            hsclk: 3,
            lock_en: 8,
            divider: 1,
            dec: 0x34,
            fraction: [0xc0, 0x0b],
            lock: [0x07, 0x07],
            calibration: [0x71, 0x0c],
        },
        Rate::Hbr2 => Params {
            hsclk: 1,
            lock_en: 8,
            divider: 2,
            dec: 0x46,
            fraction: [0x00, 0x05],
            lock: [0x0f, 0x0e],
            calibration: [0x97, 0x10],
        },
        Rate::Hbr3 => Params {
            hsclk: 0,
            lock_en: 8,
            divider: 0,
            dec: 0x34,
            fraction: [0xc0, 0x0b],
            lock: [0x17, 0x15],
            calibration: [0x71, 0x0c],
        },
    }
}
/// Source of the pixel clock divider in kHz. linux: set_vco_div.
#[must_use]
pub const fn vco_div_khz(rate: Rate) -> u32 {
    let bit = rate.symbol_khz() * 10;
    match rate {
        Rate::Rbr | Rate::Hbr => bit / 2,
        Rate::Hbr2 => bit / 4,
        Rate::Hbr3 => bit / 6,
    }
}

/// Register layout generation. linux: dp_catalog_get_dp_phy_version.
pub(crate) fn revision(p: &impl Mmio) -> Result<u32> {
    let mut id = 0;
    for i in (0..4).rev() {
        id = id << 8 | read(p, DP_PHY_REVISION_ID.at(i, 4))? & 0xff;
    }
    if id < 0x6000_0000 {
        return Err(Unsupported::Phy(id).into());
    }
    Ok(id)
}
/// Power the AUX transceiver alone. linux: dp_catalog_aux_setup_v420.
pub(crate) fn aux(p: &impl Mmio, cfg: &Config) {
    p.write(DP_PHY_PD_CTL, 0x67);
    p.write(QSERDES_COM_BIAS_EN_CLKBUFLR_EN, 0x17);
    for (i, v) in cfg.aux.into_iter().enumerate() {
        p.write(DP_PHY_AUX_CFG.at(i, 4), v.into());
    }
    p.write(DP_PHY_AUX_INTERRUPT_MASK, 0x1f);
}
/// linux: dp_catalog_aux_clear_hw_int_v420.
pub(crate) fn clear(p: &impl Mmio) -> Result<()> {
    read(p, DP_PHY_AUX_INTERRUPT_STATUS)?;
    for v in [0x1f, 0x9f, 0] {
        p.write(DP_PHY_AUX_INTERRUPT_CLEAR, v);
    }
    Ok(())
}
/// Program the PLL and both lane pairs.
/// linux: dp_catalog_ctrl_phy_lane_cfg_v420, dp_config_vco_rate_3nm.
pub(crate) fn configure(p: &impl Mmio, rate: Rate, lanes: Lanes, flipped: bool) -> Result<()> {
    let v = params(rate);
    p.write(
        DP_PHY_SPARE0,
        lanes as u32 | if flipped { 0x20 } else { 0x10 },
    );
    p.write(DP_PHY_CFG_1, 0x0f);
    let power = match (lanes, flipped) {
        (Lanes::Four, _) => 0x7d,
        (_, true) => 0x6d,
        (_, false) => 0x75,
    };
    p.write(DP_PHY_PD_CTL, power);
    for (r, v) in [
        (QSERDES_COM_SVS_MODE_CLK_SEL, 0x15),
        (QSERDES_COM_SYSCLK_EN_SEL, 0x3b),
        (QSERDES_COM_SYS_CLK_CTRL, 0x02),
        (QSERDES_COM_CLK_ENABLE1, 0x0c),
        (QSERDES_COM_SYSCLK_BUF_ENABLE, 0x06),
        (QSERDES_COM_CLK_SEL, 0x30),
        (QSERDES_COM_PLL_IVCO, 0x07),
        (QSERDES_COM_PLL_CCTRL_MODE0, 0x36),
        (QSERDES_COM_PLL_RCTRL_MODE0, 0x16),
        (QSERDES_COM_CP_CTRL_MODE0, 0x06),
        (QSERDES_COM_HSCLK_SEL_1, v.hsclk),
        (QSERDES_COM_DEC_START_MODE0, v.dec),
        (QSERDES_COM_DIV_FRAC_START1_MODE0, 0),
        (QSERDES_COM_DIV_FRAC_START2_MODE0, v.fraction[0]),
        (QSERDES_COM_DIV_FRAC_START3_MODE0, v.fraction[1]),
        (QSERDES_COM_LOCK_CMP1_MODE0, v.lock[0]),
        (QSERDES_COM_LOCK_CMP2_MODE0, v.lock[1]),
        (QSERDES_COM_LOCK_CMP_EN, v.lock_en),
        (DP_PHY_VCO_DIV, v.divider),
        (QSERDES_COM_CMN_CONFIG_1, 0x12),
        (QSERDES_COM_INTEGLOOP_GAIN0_MODE0, 0x3f),
        (QSERDES_COM_INTEGLOOP_GAIN1_MODE0, 0x00),
        (QSERDES_COM_VCO_TUNE_MAP, 0x00),
        (QSERDES_COM_BG_TIMER, 0x0a),
        (QSERDES_COM_CORECLK_DIV_MODE0, 0x14),
        (QSERDES_COM_VCO_TUNE_CTRL, 0x00),
        (QSERDES_COM_BIAS_EN_CLKBUFLR_EN, 0x17),
        (QSERDES_COM_CORE_CLK_EN, 0x0f),
        (QSERDES_COM_BIN_VCOCAL_CMP_CODE1_MODE0, v.calibration[0]),
        (QSERDES_COM_BIN_VCOCAL_CMP_CODE2_MODE0, v.calibration[1]),
        (DP_PHY_MODE, if flipped { 0x4c } else { 0x5c }),
        (DP_PHY_AUX_CFG.at(1, 4), 0x13),
        (DP_PHY_AUX_CFG.at(2, 4), 0xa4),
        (DP_PHY_TX0_TX1_LANE_CTL, 0x05),
        (DP_PHY_TX2_TX3_LANE_CTL, 0x05),
    ] {
        p.write(r, v);
    }
    both(
        p,
        &[
            (TXN_PRE_STALL_LDO_BOOST_EN, 0x30),
            (TXN_INTERFACE_SELECT, 0x3b),
            (TXN_CLKBUF_ENABLE, 0x0f),
            (TXN_RESET_TSYNC_EN, 0x03),
            (DP_TRAN_DRVR_EMP_EN, 0x0f),
            (TXN_PARRATE_REC_DETECT_IDLE_EN, 0x00),
            (DP_TX_INTERFACE_MODE, 0x00),
            (TXN_RES_CODE_LANE_OFFSET_TX, 0x0c),
            (TXN_RES_CODE_LANE_OFFSET_RX, 0x0c),
            (TXN_TX_BAND, 0x04),
        ],
    );
    // linux: set_vco_div.
    change(p, DP_PHY_VCO_DIV, 3, v.divider)
}
fn both(p: &impl Mmio, table: &[(Reg<u32>, u32)]) {
    for pair in 0..2 {
        for &(r, v) in table {
            p.write(r.at(pair, PAIR), v);
        }
    }
}
async fn poll(
    h: &(impl Sleep + Diag + ?Sized),
    what: Wait,
    p: &impl Mmio,
    r: Reg<u32>,
    bit: u32,
    bound: Bound,
) -> Result<()> {
    wait::until(h, what, bound, || match read(p, r) {
        Ok(v) if v >> bit & 1 == 0 => None,
        r => Some(r.map(|_| ())),
    })
    .await?
}
/// Start the PLL, then the lanes.
/// linux: dp_pll_enable_3nm, dp_catalog_ctrl_late_phy_init.
pub(crate) async fn enable(
    h: &(impl Sleep + Diag + ?Sized),
    p: &impl Mmio,
    t: &Timeouts,
) -> Result<()> {
    for v in [1, 5, 1, 9] {
        p.write(DP_PHY_CFG, v);
    }
    p.write(QSERDES_COM_RESETSM_CNTRL, 0x20);
    poll(h, Wait::Core, p, QSERDES_COM_C_READY_STATUS, 0, t.pll).await?;
    poll(h, Wait::Frequency, p, QSERDES_COM_CMN_STATUS, 0, t.pll).await?;
    poll(h, Wait::Lock, p, QSERDES_COM_CMN_STATUS, 1, t.pll).await?;
    p.write(DP_PHY_CFG, 0x19);
    poll(h, Wait::Sync, p, DP_PHY_STATUS, 0, t.pll).await?;
    poll(h, Wait::Ready, p, DP_PHY_STATUS, 1, t.pll).await
}
/// Drivers and bias of both lane pairs. One lane uses half of a pair.
/// linux: dp_catalog_ctrl_late_phy_init.
#[must_use]
pub const fn lane_power(lanes: Lanes, flipped: bool) -> [(u32, u32); 2] {
    let [first, second] = match lanes {
        Lanes::One => [(0x10, 0x15), (0x13, 0x3e)],
        Lanes::Two => [(0x10, 0x15), (0x10, 0x3f)],
        Lanes::Four => [(0x10, 0x3f), (0x10, 0x3f)],
    };
    if flipped {
        [second, first]
    } else {
        [first, second]
    }
}
/// Turn on the used lanes with the link clock running.
/// linux: dp_catalog_ctrl_late_phy_init, dp_catalog_ctrl_lane_pnswap_v420.
pub(crate) async fn lanes(
    h: &(impl Sleep + Diag + ?Sized),
    p: &impl Mmio,
    lanes: Lanes,
    flipped: bool,
    t: &Timeouts,
) -> Result<()> {
    for (pair, (driver, bias)) in lane_power(lanes, flipped).into_iter().enumerate() {
        p.write(TXN_HIGHZ_DRVR_EN.at(pair, PAIR), driver);
        p.write(TXN_TRANSCEIVER_BIAS_EN.at(pair, PAIR), bias);
    }
    p.write(DP_PHY_CFG, 0x18);
    // The hold time starts when the write has arrived.
    read(p, DP_PHY_STATUS)?;
    wait::delay(h, t.lanes).await;
    p.write(DP_PHY_CFG, 0x19);
    poll(h, Wait::Ready, p, DP_PHY_STATUS, 1, t.pll).await?;
    both(
        p,
        &[
            (TXN_TX_POL_INV, 0x0a),
            (TXN_TX_DRV_LVL, 0x27),
            (TXN_TX_EMP_POST1_LVL, 0x20),
        ],
    );
    Ok(())
}
/// linux: dp_catalog_ctrl_update_vx_px_v420. An impossible combination
/// keeps the default codes.
pub(crate) fn drive(p: &impl Mmio, levels: &Levels, drive: Drive) {
    let set = |(swing, pre)| {
        both(p, &[(TXN_TX_DRV_LVL, swing), (TXN_TX_EMP_POST1_LVL, pre)]);
    };
    set((0x2a, 0x20));
    if let Some(codes) = levels.codes(drive) {
        set(codes);
    }
}
/// linux: dp_pll_disable_3nm.
pub(crate) fn disable(p: &impl Mmio) {
    p.write(DP_PHY_PD_CTL, 2);
}

/// Reset the common block and give all lanes to the display. Only for a
/// connector without USB 3 lanes. `com` is the window [`regs::COM`].
/// linux: dp_catalog_ctrl_usb_reset.
pub fn exclusive(com: &impl Mmio, flipped: bool) -> Result<()> {
    com.write(regs::USB3_DP_COM_RESET_OVRD_CTRL, 0x0a);
    com.write(regs::USB3_DP_COM_PHY_MODE_CTRL, 2);
    com.write(regs::USB3_DP_COM_SW_RESET, 1);
    com.write(regs::USB3_DP_COM_TYPEC_CTRL, 2 | u32::from(flipped));
    com.write(regs::USB3_DP_COM_SWI_CTRL, 0);
    com.write(regs::USB3_DP_COM_SW_RESET, 0);
    com.write(regs::USB3_DP_COM_POWER_DOWN_CTRL, 1);
    com.write(regs::USB3_DP_COM_RESET_OVRD_CTRL, 0);
    match com.read(regs::USB3_DP_COM_PHY_MODE_CTRL) {
        u32::MAX => Err(Error::Gone),
        _ => Ok(()),
    }
}
