//! Qualcomm QMP v3 UFS M-PHY. One independent mapping, with 0x400
//! between TX or RX slices. Offsets and analogue trim values from
//! `drivers/phy/qualcomm/phy-qcom-ufs-qmp-v3.h`.
//!
//! The second lane shares its calibration with lane 0. The PCS
//! multi-lane latch sits between the CDR and offset trim writes.
//! Series B overrides only the VCO map, after both lanes.

use super::{
    Timeouts, read,
    regs::{PHY_SOFT_RESET, REG_UFS_CFG1},
    update,
};
use crate::{
    Fault, Result, Wait,
    platform::{Limits, Series},
};
use hw::{Barrier, Fence, Hal, Mmio, Reg, wait};

/// Register names for tracing and the device model.
pub mod regs {
    hw::regs! {
        /// QMP v3 common, TX, RX and PCS registers.
        pub map QMP_V3 {
            /// `QSERDES_COM_BG_TIMER`.
            QSERDES_COM_BG_TIMER: u32 = 0x00c, unordered;
            /// `QSERDES_COM_BIAS_EN_CLKBUFLR_EN`.
            QSERDES_COM_BIAS_EN_CLKBUFLR_EN: u32 = 0x034, unordered;
            /// `QSERDES_COM_SYS_CLK_CTRL`.
            QSERDES_COM_SYS_CLK_CTRL: u32 = 0x03c, unordered;
            /// `QSERDES_COM_PLL_IVCO`.
            QSERDES_COM_PLL_IVCO: u32 = 0x048, unordered;
            /// `QSERDES_COM_CP_CTRL_MODE0`.
            QSERDES_COM_CP_CTRL_MODE0: u32 = 0x060, unordered;
            /// `QSERDES_COM_CP_CTRL_MODE1`.
            QSERDES_COM_CP_CTRL_MODE1: u32 = 0x064, unordered;
            /// `QSERDES_COM_PLL_RCTRL_MODE0`.
            QSERDES_COM_PLL_RCTRL_MODE0: u32 = 0x068, unordered;
            /// `QSERDES_COM_PLL_RCTRL_MODE1`.
            QSERDES_COM_PLL_RCTRL_MODE1: u32 = 0x06c, unordered;
            /// `QSERDES_COM_PLL_CCTRL_MODE0`.
            QSERDES_COM_PLL_CCTRL_MODE0: u32 = 0x070, unordered;
            /// `QSERDES_COM_PLL_CCTRL_MODE1`.
            QSERDES_COM_PLL_CCTRL_MODE1: u32 = 0x074, unordered;
            /// `QSERDES_COM_SYSCLK_EN_SEL`.
            QSERDES_COM_SYSCLK_EN_SEL: u32 = 0x080, unordered;
            /// `QSERDES_COM_RESETSM_CNTRL`.
            QSERDES_COM_RESETSM_CNTRL: u32 = 0x088, unordered;
            /// `QSERDES_COM_LOCK_CMP_EN`.
            QSERDES_COM_LOCK_CMP_EN: u32 = 0x090, unordered;
            /// `QSERDES_COM_LOCK_CMP1_MODE0`.
            QSERDES_COM_LOCK_CMP1_MODE0: u32 = 0x098, unordered;
            /// `QSERDES_COM_LOCK_CMP2_MODE0`.
            QSERDES_COM_LOCK_CMP2_MODE0: u32 = 0x09c, unordered;
            /// `QSERDES_COM_LOCK_CMP1_MODE1`.
            QSERDES_COM_LOCK_CMP1_MODE1: u32 = 0x0a4, unordered;
            /// `QSERDES_COM_LOCK_CMP2_MODE1`.
            QSERDES_COM_LOCK_CMP2_MODE1: u32 = 0x0a8, unordered;
            /// `QSERDES_COM_DEC_START_MODE0`.
            QSERDES_COM_DEC_START_MODE0: u32 = 0x0b0, unordered;
            /// `QSERDES_COM_DEC_START_MODE1`.
            QSERDES_COM_DEC_START_MODE1: u32 = 0x0b4, unordered;
            /// `QSERDES_COM_INTEGLOOP_GAIN0_MODE0`.
            QSERDES_COM_INTEGLOOP_GAIN0_MODE0: u32 = 0x0d8, unordered;
            /// `QSERDES_COM_INTEGLOOP_GAIN1_MODE0`.
            QSERDES_COM_INTEGLOOP_GAIN1_MODE0: u32 = 0x0dc, unordered;
            /// `QSERDES_COM_INTEGLOOP_GAIN0_MODE1`.
            QSERDES_COM_INTEGLOOP_GAIN0_MODE1: u32 = 0x0e0, unordered;
            /// `QSERDES_COM_INTEGLOOP_GAIN1_MODE1`.
            QSERDES_COM_INTEGLOOP_GAIN1_MODE1: u32 = 0x0e4, unordered;
            /// `QSERDES_COM_VCO_TUNE_CTRL`.
            QSERDES_COM_VCO_TUNE_CTRL: u32 = 0x0ec, unordered;
            /// `QSERDES_COM_VCO_TUNE_MAP`.
            QSERDES_COM_VCO_TUNE_MAP: u32 = 0x0f0, unordered;
            /// `QSERDES_COM_VCO_TUNE1_MODE0`.
            QSERDES_COM_VCO_TUNE1_MODE0: u32 = 0x0f4, unordered;
            /// `QSERDES_COM_VCO_TUNE2_MODE0`.
            QSERDES_COM_VCO_TUNE2_MODE0: u32 = 0x0f8, unordered;
            /// `QSERDES_COM_VCO_TUNE1_MODE1`.
            QSERDES_COM_VCO_TUNE1_MODE1: u32 = 0x0fc, unordered;
            /// `QSERDES_COM_VCO_TUNE2_MODE1`.
            QSERDES_COM_VCO_TUNE2_MODE1: u32 = 0x100, unordered;
            /// `QSERDES_COM_VCO_TUNE_INITVAL1`.
            QSERDES_COM_VCO_TUNE_INITVAL1: u32 = 0x104, unordered;
            /// `QSERDES_COM_VCO_TUNE_INITVAL2`.
            QSERDES_COM_VCO_TUNE_INITVAL2: u32 = 0x108, unordered;
            /// `QSERDES_COM_CLK_SELECT`.
            QSERDES_COM_CLK_SELECT: u32 = 0x138, unordered;
            /// `QSERDES_COM_HSCLK_SEL`.
            QSERDES_COM_HSCLK_SEL: u32 = 0x13c, unordered;
            /// `QSERDES_COM_CORE_CLK_EN`.
            QSERDES_COM_CORE_CLK_EN: u32 = 0x154, unordered;
            /// `QSERDES_COM_CMN_CONFIG`.
            QSERDES_COM_CMN_CONFIG: u32 = 0x15c, unordered;
            /// `QSERDES_COM_SVS_MODE_CLK_SEL`.
            QSERDES_COM_SVS_MODE_CLK_SEL: u32 = 0x164, unordered;
            /// `QSERDES_TX_RES_CODE_LANE_OFFSET_TX`.
            QSERDES_TX_RES_CODE_LANE_OFFSET_TX: u32 = 0x444, array(2,0x400), unordered;
            /// `QSERDES_TX_RES_CODE_LANE_OFFSET_RX`.
            QSERDES_TX_RES_CODE_LANE_OFFSET_RX: u32 = 0x448, array(2,0x400), unordered;
            /// `QSERDES_TX_LANE_MODE_1`.
            QSERDES_TX_LANE_MODE_1: u32 = 0x48c, array(2,0x400), unordered;
            /// `QSERDES_RX_UCDR_FO_GAIN`.
            QSERDES_RX_UCDR_FO_GAIN: u32 = 0x608, array(2,0x400), unordered;
            /// `QSERDES_RX_UCDR_SVS_SO_GAIN_HALF`.
            QSERDES_RX_UCDR_SVS_SO_GAIN_HALF: u32 = 0x624, array(2,0x400), unordered;
            /// `QSERDES_RX_UCDR_SVS_SO_GAIN_QUARTER`.
            QSERDES_RX_UCDR_SVS_SO_GAIN_QUARTER: u32 = 0x628, array(2,0x400), unordered;
            /// `QSERDES_RX_UCDR_SVS_SO_GAIN`.
            QSERDES_RX_UCDR_SVS_SO_GAIN: u32 = 0x62c, array(2,0x400), unordered;
            /// `QSERDES_RX_UCDR_FASTLOCK_FO_GAIN`.
            QSERDES_RX_UCDR_FASTLOCK_FO_GAIN: u32 = 0x630, array(2,0x400), unordered;
            /// `QSERDES_RX_UCDR_SO_SATURATION_AND_ENABLE`.
            QSERDES_RX_UCDR_SO_SATURATION_AND_ENABLE: u32 = 0x634, array(2,0x400), unordered;
            /// `QSERDES_RX_UCDR_FASTLOCK_COUNT_LOW`.
            QSERDES_RX_UCDR_FASTLOCK_COUNT_LOW: u32 = 0x63c, array(2,0x400), unordered;
            /// `QSERDES_RX_UCDR_PI_CONTROLS`.
            QSERDES_RX_UCDR_PI_CONTROLS: u32 = 0x644, array(2,0x400), unordered;
            /// `QSERDES_RX_RX_TERM_BW`.
            QSERDES_RX_RX_TERM_BW: u32 = 0x67c, array(2,0x400), unordered;
            /// `QSERDES_RX_RX_EQU_ADAPTOR_CNTRL2`.
            QSERDES_RX_RX_EQU_ADAPTOR_CNTRL2: u32 = 0x6d4, array(2,0x400), unordered;
            /// `QSERDES_RX_RX_EQU_ADAPTOR_CNTRL3`.
            QSERDES_RX_RX_EQU_ADAPTOR_CNTRL3: u32 = 0x6d8, array(2,0x400), unordered;
            /// `QSERDES_RX_RX_EQU_ADAPTOR_CNTRL4`.
            QSERDES_RX_RX_EQU_ADAPTOR_CNTRL4: u32 = 0x6dc, array(2,0x400), unordered;
            /// `QSERDES_RX_SIGDET_CNTRL`.
            QSERDES_RX_SIGDET_CNTRL: u32 = 0x704, array(2,0x400), unordered;
            /// `QSERDES_RX_SIGDET_LVL`.
            QSERDES_RX_SIGDET_LVL: u32 = 0x708, array(2,0x400), unordered;
            /// `QSERDES_RX_SIGDET_DEGLITCH_CNTRL`.
            QSERDES_RX_SIGDET_DEGLITCH_CNTRL: u32 = 0x70c, array(2,0x400), unordered;
            /// `QSERDES_RX_RX_INTERFACE_MODE`.
            QSERDES_RX_RX_INTERFACE_MODE: u32 = 0x71c, array(2,0x400), unordered;
            /// `QSERDES_RX_RX_MODE_00`.
            QSERDES_RX_RX_MODE_00: u32 = 0x764, array(2,0x400), unordered;
            /// `UFS_PHY_PHY_START`.
            UFS_PHY_PHY_START: u32 = 0xc00, unordered;
            /// `UFS_PHY_POWER_DOWN_CONTROL`.
            UFS_PHY_POWER_DOWN_CONTROL: u32 = 0xc04, unordered;
            /// `UFS_PHY_TX_LARGE_AMP_DRV_LVL`.
            UFS_PHY_TX_LARGE_AMP_DRV_LVL: u32 = 0xc2c, unordered;
            /// `UFS_PHY_TX_LARGE_AMP_POST_EMP_LVL`.
            UFS_PHY_TX_LARGE_AMP_POST_EMP_LVL: u32 = 0xc30, unordered;
            /// `UFS_PHY_TX_SMALL_AMP_DRV_LVL`.
            UFS_PHY_TX_SMALL_AMP_DRV_LVL: u32 = 0xc34, unordered;
            /// `UFS_PHY_TX_SMALL_AMP_POST_EMP_LVL`.
            UFS_PHY_TX_SMALL_AMP_POST_EMP_LVL: u32 = 0xc38, unordered;
            /// `UFS_PHY_LINECFG_DISABLE`.
            UFS_PHY_LINECFG_DISABLE: u32 = 0xd30, unordered;
            /// `UFS_PHY_RX_SYM_RESYNC_CTRL`.
            UFS_PHY_RX_SYM_RESYNC_CTRL: u32 = 0xd34, unordered;
            /// `UFS_PHY_RX_MIN_HIBERN8_TIME`.
            UFS_PHY_RX_MIN_HIBERN8_TIME: u32 = 0xd38, unordered;
            /// `UFS_PHY_RX_SIGDET_CTRL1`.
            UFS_PHY_RX_SIGDET_CTRL1: u32 = 0xd3c, unordered;
            /// `UFS_PHY_RX_SIGDET_CTRL2`.
            UFS_PHY_RX_SIGDET_CTRL2: u32 = 0xd40, unordered;
            /// `UFS_PHY_PCS_READY_STATUS`.
            UFS_PHY_PCS_READY_STATUS: u32 = 0xd60, unordered;
            /// `UFS_PHY_TX_MID_TERM_CTRL1`.
            UFS_PHY_TX_MID_TERM_CTRL1: u32 = 0xdbc, unordered;
            /// `UFS_PHY_MULTI_LANE_CTRL1`.
            UFS_PHY_MULTI_LANE_CTRL1: u32 = 0xdc4, unordered;
        }
    }
}
use regs::{
    QSERDES_COM_BG_TIMER, QSERDES_COM_BIAS_EN_CLKBUFLR_EN, QSERDES_COM_CLK_SELECT,
    QSERDES_COM_CMN_CONFIG, QSERDES_COM_CORE_CLK_EN, QSERDES_COM_CP_CTRL_MODE0,
    QSERDES_COM_CP_CTRL_MODE1, QSERDES_COM_DEC_START_MODE0, QSERDES_COM_DEC_START_MODE1,
    QSERDES_COM_HSCLK_SEL, QSERDES_COM_INTEGLOOP_GAIN0_MODE0, QSERDES_COM_INTEGLOOP_GAIN0_MODE1,
    QSERDES_COM_INTEGLOOP_GAIN1_MODE0, QSERDES_COM_INTEGLOOP_GAIN1_MODE1, QSERDES_COM_LOCK_CMP_EN,
    QSERDES_COM_LOCK_CMP1_MODE0, QSERDES_COM_LOCK_CMP1_MODE1, QSERDES_COM_LOCK_CMP2_MODE0,
    QSERDES_COM_LOCK_CMP2_MODE1, QSERDES_COM_PLL_CCTRL_MODE0, QSERDES_COM_PLL_CCTRL_MODE1,
    QSERDES_COM_PLL_IVCO, QSERDES_COM_PLL_RCTRL_MODE0, QSERDES_COM_PLL_RCTRL_MODE1,
    QSERDES_COM_RESETSM_CNTRL, QSERDES_COM_SVS_MODE_CLK_SEL, QSERDES_COM_SYS_CLK_CTRL,
    QSERDES_COM_SYSCLK_EN_SEL, QSERDES_COM_VCO_TUNE_CTRL, QSERDES_COM_VCO_TUNE_INITVAL1,
    QSERDES_COM_VCO_TUNE_INITVAL2, QSERDES_COM_VCO_TUNE_MAP, QSERDES_COM_VCO_TUNE1_MODE0,
    QSERDES_COM_VCO_TUNE1_MODE1, QSERDES_COM_VCO_TUNE2_MODE0, QSERDES_COM_VCO_TUNE2_MODE1,
    QSERDES_RX_RX_EQU_ADAPTOR_CNTRL2, QSERDES_RX_RX_EQU_ADAPTOR_CNTRL3,
    QSERDES_RX_RX_EQU_ADAPTOR_CNTRL4, QSERDES_RX_RX_INTERFACE_MODE, QSERDES_RX_RX_MODE_00,
    QSERDES_RX_RX_TERM_BW, QSERDES_RX_SIGDET_CNTRL, QSERDES_RX_SIGDET_DEGLITCH_CNTRL,
    QSERDES_RX_SIGDET_LVL, QSERDES_RX_UCDR_FASTLOCK_COUNT_LOW, QSERDES_RX_UCDR_FASTLOCK_FO_GAIN,
    QSERDES_RX_UCDR_FO_GAIN, QSERDES_RX_UCDR_PI_CONTROLS, QSERDES_RX_UCDR_SO_SATURATION_AND_ENABLE,
    QSERDES_RX_UCDR_SVS_SO_GAIN, QSERDES_RX_UCDR_SVS_SO_GAIN_HALF,
    QSERDES_RX_UCDR_SVS_SO_GAIN_QUARTER, QSERDES_TX_LANE_MODE_1,
    QSERDES_TX_RES_CODE_LANE_OFFSET_RX, QSERDES_TX_RES_CODE_LANE_OFFSET_TX,
    UFS_PHY_LINECFG_DISABLE, UFS_PHY_MULTI_LANE_CTRL1, UFS_PHY_PCS_READY_STATUS, UFS_PHY_PHY_START,
    UFS_PHY_POWER_DOWN_CONTROL, UFS_PHY_RX_MIN_HIBERN8_TIME, UFS_PHY_RX_SIGDET_CTRL1,
    UFS_PHY_RX_SIGDET_CTRL2, UFS_PHY_RX_SYM_RESYNC_CTRL, UFS_PHY_TX_LARGE_AMP_DRV_LVL,
    UFS_PHY_TX_LARGE_AMP_POST_EMP_LVL, UFS_PHY_TX_MID_TERM_CTRL1, UFS_PHY_TX_SMALL_AMP_DRV_LVL,
    UFS_PHY_TX_SMALL_AMP_POST_EMP_LVL,
};

const COMMON: &[(Reg<u32>, u8)] = &[
    (UFS_PHY_POWER_DOWN_CONTROL, 0x01),
    (QSERDES_COM_CMN_CONFIG, 0x06),
    (QSERDES_COM_SYSCLK_EN_SEL, 0xd5),
    (QSERDES_COM_RESETSM_CNTRL, 0x20),
    (QSERDES_COM_CLK_SELECT, 0x30),
    (QSERDES_COM_SYS_CLK_CTRL, 0x02),
    (QSERDES_COM_BIAS_EN_CLKBUFLR_EN, 0x04),
    (QSERDES_COM_BG_TIMER, 0x0a),
    (QSERDES_COM_HSCLK_SEL, 0x00),
    (QSERDES_COM_LOCK_CMP_EN, 0x01),
    (QSERDES_COM_VCO_TUNE_CTRL, 0x00),
    (QSERDES_COM_CORE_CLK_EN, 0x00),
    (QSERDES_COM_VCO_TUNE_MAP, 0x04),
    (QSERDES_COM_SVS_MODE_CLK_SEL, 0x05),
    (QSERDES_COM_PLL_IVCO, 0x07),
    (QSERDES_COM_VCO_TUNE_INITVAL1, 0xff),
    (QSERDES_COM_VCO_TUNE_INITVAL2, 0x00),
    (QSERDES_COM_DEC_START_MODE0, 0x82),
    (QSERDES_COM_CP_CTRL_MODE0, 0x06),
    (QSERDES_COM_PLL_RCTRL_MODE0, 0x16),
    (QSERDES_COM_PLL_CCTRL_MODE0, 0x36),
    (QSERDES_COM_INTEGLOOP_GAIN0_MODE0, 0x3f),
    (QSERDES_COM_INTEGLOOP_GAIN1_MODE0, 0x00),
    (QSERDES_COM_VCO_TUNE1_MODE0, 0xda),
    (QSERDES_COM_VCO_TUNE2_MODE0, 0x01),
    (QSERDES_COM_LOCK_CMP1_MODE0, 0xff),
    (QSERDES_COM_LOCK_CMP2_MODE0, 0x0c),
    (QSERDES_COM_DEC_START_MODE1, 0x98),
    (QSERDES_COM_CP_CTRL_MODE1, 0x06),
    (QSERDES_COM_PLL_RCTRL_MODE1, 0x16),
    (QSERDES_COM_PLL_CCTRL_MODE1, 0x36),
    (QSERDES_COM_INTEGLOOP_GAIN0_MODE1, 0x3f),
    (QSERDES_COM_INTEGLOOP_GAIN1_MODE1, 0x00),
    (QSERDES_COM_VCO_TUNE1_MODE1, 0xc1),
    (QSERDES_COM_VCO_TUNE2_MODE1, 0x00),
    (QSERDES_COM_LOCK_CMP1_MODE1, 0x32),
    (QSERDES_COM_LOCK_CMP2_MODE1, 0x0f),
];

const LANE: &[(Reg<u32>, u8)] = &[
    (QSERDES_TX_LANE_MODE_1, 0x06),
    (QSERDES_RX_SIGDET_LVL, 0x24),
    (QSERDES_RX_SIGDET_CNTRL, 0x0f),
    (QSERDES_RX_SIGDET_DEGLITCH_CNTRL, 0x1e),
    (QSERDES_RX_RX_INTERFACE_MODE, 0x40),
    (QSERDES_RX_UCDR_FASTLOCK_FO_GAIN, 0x0b),
    (QSERDES_RX_RX_TERM_BW, 0x5b),
    (QSERDES_RX_RX_EQU_ADAPTOR_CNTRL2, 0x06),
    (QSERDES_RX_RX_EQU_ADAPTOR_CNTRL3, 0x04),
    (QSERDES_RX_RX_EQU_ADAPTOR_CNTRL4, 0x1b),
    (QSERDES_RX_UCDR_SVS_SO_GAIN_HALF, 0x04),
    (QSERDES_RX_UCDR_SVS_SO_GAIN_QUARTER, 0x04),
    (QSERDES_RX_UCDR_SVS_SO_GAIN, 0x04),
    (QSERDES_RX_UCDR_SO_SATURATION_AND_ENABLE, 0x5b),
    (QSERDES_RX_UCDR_PI_CONTROLS, 0x81),
    (QSERDES_RX_UCDR_FASTLOCK_COUNT_LOW, 0x80),
];

const TRIMS: &[(Reg<u32>, u8)] = &[
    (QSERDES_TX_RES_CODE_LANE_OFFSET_TX, 0x04),
    (QSERDES_TX_RES_CODE_LANE_OFFSET_RX, 0x07),
    (QSERDES_RX_RX_MODE_00, 0x59),
    (QSERDES_RX_UCDR_FO_GAIN, 0x0c),
];

const PCS: &[(Reg<u32>, u8)] = &[
    (UFS_PHY_RX_SIGDET_CTRL2, 0x6f),
    (UFS_PHY_TX_LARGE_AMP_DRV_LVL, 0x0f),
    (UFS_PHY_TX_SMALL_AMP_DRV_LVL, 0x02),
    (UFS_PHY_RX_SYM_RESYNC_CTRL, 0x03),
    (UFS_PHY_TX_MID_TERM_CTRL1, 0x43),
    (UFS_PHY_TX_LARGE_AMP_POST_EMP_LVL, 0x12),
    (UFS_PHY_TX_SMALL_AMP_POST_EMP_LVL, 0x0f),
    (UFS_PHY_RX_SIGDET_CTRL1, 0x0f),
    (UFS_PHY_RX_MIN_HIBERN8_TIME, 0xff),
];

/// The QMP v3 PHY and its register mapping. Supply the full block,
/// starting at QSERDES COM, to [`QmpV3::new`].
pub struct QmpV3<M>(M);

impl<M: Mmio> QmpV3<M> {
    /// Acquire the mapping without changing power, clocks or reset.
    pub const fn new(mmio: M) -> Self {
        Self(mmio)
    }

    /// Release the mapping after power-down.
    pub fn into_inner(self) -> M {
        self.0
    }

    /// Leave or enter analogue power collapse after the analogue rail
    /// comes up or before it goes away.
    pub fn power<B: Barrier + ?Sized>(&mut self, b: &B, on: bool) -> Result<()> {
        self.0.write(UFS_PHY_POWER_DOWN_CONTROL, u32::from(on));
        b.fence(Fence::Full);
        if read(&self.0, UFS_PHY_POWER_DOWN_CONTROL)? & 1 != u32::from(on) {
            return Err(Fault::Resource.into());
        }
        Ok(())
    }

    /// Receive LineCfg during link startup.
    pub fn line_cfg<B: Barrier + ?Sized>(&mut self, b: &B, receive: bool) -> Result<()> {
        update(
            &self.0,
            UFS_PHY_LINECFG_DISABLE,
            2,
            u32::from(!receive) << 1,
        )?;
        b.fence(Fence::Full);
        Ok(())
    }

    fn write(&self, table: &[(Reg<u32>, u8)], lane: usize) {
        for &(r, v) in table {
            self.0.write(r.at(lane, 0x400), u32::from(v));
        }
    }

    fn lane(&self, index: usize) {
        self.write(LANE, index);
        if index == 1 {
            self.0.write(UFS_PHY_MULTI_LANE_CTRL1, 2);
        }
        self.write(TRIMS, index);
    }

    /// Calibrate under the PHY soft reset supplied by the host block.
    /// Power and reference clocks must be on, symbol clocks still off.
    /// linux: `ufs_qcom_phy_qmp_v3_phy_calibrate()`,
    /// `ufs_qcom_reset_assert()`, `ufs_qcom_reset_deassert()`.
    pub async fn calibrate<H: Hal + ?Sized, T: Mmio>(
        &mut self,
        h: &H,
        host: &T,
        limits: Limits,
        t: &Timeouts,
    ) -> Result<()> {
        limits.validate(3)?;
        update(host, REG_UFS_CFG1, PHY_SOFT_RESET, PHY_SOFT_RESET)?;
        h.fence(Fence::Full);
        wait::delay(h, t.phy_reset).await;
        self.write(COMMON, 0);
        self.lane(0);
        self.write(PCS, 0);
        if limits.lanes == 2 {
            self.lane(1);
        }
        if limits.series == Series::B {
            self.0.write(QSERDES_COM_VCO_TUNE_MAP, 0x44);
        }
        h.fence(Fence::Full);
        update(host, REG_UFS_CFG1, PHY_SOFT_RESET, 0)?;
        h.fence(Fence::Full);
        wait::delay(h, t.phy_reset).await;
        update(&self.0, UFS_PHY_PHY_START, 1, 1)?;
        h.fence(Fence::Full);
        self.ready(h, t).await
    }

    // linux: ufs_qcom_phy_qmp_v3_is_pcs_ready. Require a stable
    // source before handing either symbol clock to the host.
    pub(super) async fn ready<H: Hal + ?Sized>(&self, h: &H, t: &Timeouts) -> Result<()> {
        wait::bit(
            h,
            Wait::Pcs,
            &self.0,
            UFS_PHY_PCS_READY_STATUS,
            hw::Field::bit(0),
            true,
            t.pcs,
        )
        .await?;
        Ok(())
    }
}
