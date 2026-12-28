//! Qualcomm QMP UFS M-PHY. One independent mapping per PHY.
//!
//! [`Generation`] picks the register layout, the calibration tables and
//! the supplies. The reset, SERDES start and lock sequence is shared.
//!
//! QMP v3 has 0x400 between TX or RX slices. Offsets and analogue trim
//! values are from `drivers/phy/qualcomm/phy-qcom-ufs-qmp-v3.h`. The
//! second lane shares its calibration with lane 0. The PCS multi-lane
//! latch sits between the CDR and offset trim writes. Series B overrides
//! only the VCO map, after both lanes. QMP v4 of SM8850 is in [`canoe`].

use super::{
    Gate, Timeouts, read,
    regs::{PHY_SOFT_RESET, REG_UFS_CFG1},
    update,
};
use crate::{
    Fault, Result, Wait,
    platform::{Limits, Series},
};
use hw::{Barrier, Fence, Hal, Mmio, Reg, wait};

pub mod canoe;

/// PHY generation, fixed by the SoC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Generation {
    /// QMP v3 (`qcom,ufs-phy-qmp-v3`), through HS-G3.
    V3,
    /// QMP v4 of SM8850 (`qcom,ufs-phy-qmp-v4-canoe`), through HS-G5.
    V4Canoe,
}

// Registers used outside calibration.
struct Layout {
    power: Reg<u32>,
    line_cfg: Reg<u32>,
    start: Reg<u32>,
    ready: Reg<u32>,
}

impl Generation {
    const fn layout(self) -> Layout {
        match self {
            Self::V3 => Layout {
                power: UFS_PHY_POWER_DOWN_CONTROL,
                line_cfg: UFS_PHY_LINECFG_DISABLE,
                start: UFS_PHY_PHY_START,
                ready: UFS_PHY_PCS_READY_STATUS,
            },
            Self::V4Canoe => Layout {
                power: canoe::regs::UFS_PHY_POWER_DOWN_CONTROL,
                line_cfg: canoe::regs::UFS_PHY_LINECFG_DISABLE,
                start: canoe::regs::UFS_PHY_PHY_START,
                ready: canoe::regs::UFS_PHY_PCS_READY_STATUS,
            },
        }
    }

    /// Fastest gear with a calibration table.
    #[must_use]
    pub const fn max_gear(self) -> u8 {
        match self {
            Self::V3 => 3,
            Self::V4Canoe => 5,
        }
    }

    /// Host revisions this PHY is paired with. The vendor driver treats
    /// every revision from 6 on alike.
    #[must_use]
    pub const fn serves(self, major: u8) -> bool {
        match self {
            Self::V3 => matches!(major, 2..=4),
            Self::V4Canoe => major >= 6,
        }
    }

    /// Supplies and clocks in the order they come up, before the symbol
    /// clocks. linux: `ufs_qcom_phy_power_on()` and
    /// `ufs_qcom_phy_enable_ref_clk()`.
    #[must_use]
    pub const fn supplies(self) -> &'static [Gate] {
        match self {
            Self::V3 => &[
                Gate::Analog,
                Gate::Pll,
                Gate::Interface,
                Gate::ReferenceSource,
                Gate::ReferenceParent,
                Gate::Reference,
                Gate::Auxiliary,
                Gate::Pad,
            ],
            Self::V4Canoe => &[
                Gate::Qref,
                Gate::Refgen,
                Gate::Analog,
                Gate::Domain,
                Gate::Pll,
                Gate::QrefClock,
                Gate::ReferenceSource,
                Gate::Auxiliary,
                Gate::Pad,
            ],
        }
    }

    /// The gate that makes the PHY's own power control reachable.
    pub(super) const fn power_gate(self) -> usize {
        match self {
            Self::V3 => 0,
            Self::V4Canoe => 3,
        }
    }
}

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

/// The PHY and its register mapping. Supply the full block, starting at
/// QSERDES COM, to [`Qmp::new`].
pub struct Qmp<M> {
    mmio: M,
    generation: Generation,
    lanes: u8,
}

impl<M: Mmio> Qmp<M> {
    /// Acquire the mapping without changing power, clocks or reset.
    pub const fn new(mmio: M, generation: Generation, lanes: u8) -> Self {
        Self {
            mmio,
            generation,
            lanes,
        }
    }

    /// Which tables apply.
    pub const fn generation(&self) -> Generation {
        self.generation
    }

    /// Release the mapping after power-down.
    pub fn into_inner(self) -> M {
        self.mmio
    }

    /// Leave or enter analogue power collapse after the analogue rail
    /// comes up or before it goes away.
    pub fn power<B: Barrier + ?Sized>(&mut self, b: &B, on: bool) -> Result<()> {
        if on {
            self.pull_down(b, false)?;
        }
        let r = self.generation.layout().power;
        self.mmio.write(r, u32::from(on));
        b.fence(Fence::Full);
        if read(&self.mmio, r)? & 1 != u32::from(on) {
            return Err(Fault::Resource.into());
        }
        if on { Ok(()) } else { self.pull_down(b, true) }
    }

    // linux: ufs_qcom_phy_qmp_v4_tx_pull_down_ctrl().
    fn pull_down<B: Barrier + ?Sized>(&self, b: &B, on: bool) -> Result<()> {
        if self.generation == Generation::V3 {
            return Ok(());
        }
        let edge = canoe::regs::CLOCK_EDGE;
        for lane in 0..usize::from(self.lanes) {
            let r = canoe::regs::QSERDES_RX_RX_INTERFACE_MODE.at(lane, 0x800);
            update(&self.mmio, r, edge, if on { edge } else { 0 })?;
        }
        b.fence(Fence::Full);
        Ok(())
    }

    /// Apply the transmitter de-emphasis that some devices need. Repeat
    /// after each calibration. A no-op on QMP v3.
    /// linux: `ufs_qcom_phy_qmp_v4_tx_hs_equalizer_config()`.
    pub fn equalize<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<()> {
        if self.generation == Generation::V4Canoe {
            let value = canoe::regs::DEEMPHASIS;
            update(
                &self.mmio,
                canoe::regs::UFS_PHY_TX_POST_EMP_G4_G5,
                u32::MAX,
                value,
            )?;
            b.fence(Fence::Full);
        }
        Ok(())
    }

    /// Receive LineCfg during link startup.
    pub fn line_cfg<B: Barrier + ?Sized>(&mut self, b: &B, receive: bool) -> Result<()> {
        update(
            &self.mmio,
            self.generation.layout().line_cfg,
            2,
            u32::from(!receive) << 1,
        )?;
        b.fence(Fence::Full);
        Ok(())
    }

    fn write(&self, table: &[(Reg<u32>, u8)], lane: usize) {
        for &(r, v) in table {
            self.mmio.write(r.at(lane, 0x400), u32::from(v));
        }
    }

    fn lane(&self, index: usize) {
        self.write(LANE, index);
        if index == 1 {
            self.mmio.write(UFS_PHY_MULTI_LANE_CTRL1, 2);
        }
        self.write(TRIMS, index);
    }

    // linux: ufs_qcom_phy_qmp_v3_phy_calibrate().
    fn calibrate_v3(&self, series: Series) {
        self.write(COMMON, 0);
        self.lane(0);
        self.write(PCS, 0);
        if self.lanes == 2 {
            self.lane(1);
        }
        if series == Series::B {
            self.mmio.write(QSERDES_COM_VCO_TUNE_MAP, 0x44);
        }
    }

    // linux: ufs_qcom_phy_qmp_v4_phy_calibrate(). It refuses gears
    // below 4 as a calibration target. Such a device negotiates down
    // from the HS-G4 settings.
    fn calibrate_canoe<B: Barrier + ?Sized>(&self, b: &B, limits: Limits) {
        self.mmio.write(canoe::regs::UFS_PHY_SW_RESET, 1);
        b.fence(Fence::Full);
        self.write(canoe::COMMON, 0);
        if limits.hs_gear < 5 {
            self.write(canoe::GEAR4, 0);
        }
        if self.lanes == 2 {
            self.write(canoe::TWO_LANES, 0);
        }
        if limits.series == Series::B {
            self.write(canoe::RATE_B, 0);
        }
        self.mmio.write(canoe::regs::UFS_PHY_SW_RESET, 0);
    }

    /// Calibrate under the PHY soft reset supplied by the host block.
    /// Power and reference clocks must be on, symbol clocks still off.
    /// linux: `ufs_qcom_reset_assert()`, `ufs_qcom_reset_deassert()`.
    pub async fn calibrate<H: Hal + ?Sized, T: Mmio>(
        &mut self,
        h: &H,
        host: &T,
        limits: Limits,
        t: &Timeouts,
    ) -> Result<()> {
        limits.validate(self.generation.max_gear())?;
        update(host, REG_UFS_CFG1, PHY_SOFT_RESET, PHY_SOFT_RESET)?;
        h.fence(Fence::Full);
        wait::delay(h, t.phy_reset).await;
        match self.generation {
            Generation::V3 => self.calibrate_v3(limits.series),
            Generation::V4Canoe => self.calibrate_canoe(h, limits),
        }
        h.fence(Fence::Full);
        update(host, REG_UFS_CFG1, PHY_SOFT_RESET, 0)?;
        h.fence(Fence::Full);
        wait::delay(h, t.phy_reset).await;
        update(&self.mmio, self.generation.layout().start, 1, 1)?;
        h.fence(Fence::Full);
        self.ready(h, t).await
    }

    // linux: ufs_qcom_phy_qmp_v3_is_pcs_ready. Require a stable
    // source before handing either symbol clock to the host.
    pub(super) async fn ready<H: Hal + ?Sized>(&self, h: &H, t: &Timeouts) -> Result<()> {
        wait::bit(
            h,
            Wait::Pcs,
            &self.mmio,
            self.generation.layout().ready,
            hw::Field::bit(0),
            true,
            t.pcs,
        )
        .await?;
        Ok(())
    }
}
