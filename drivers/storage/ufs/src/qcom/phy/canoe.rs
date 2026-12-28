//! QMP v4 UFS M-PHY of SM8850, on 3 nm. Offsets and trims are from
//! `drivers/phy/qualcomm/phy-qcom-ufs-qmp-v4-canoe.h`.
//!
//! The table names only lane 0. The vendor driver selects two lanes
//! afterwards through `MULTI_LANE_CTRL1` and writes no lane 1 trims.

use hw::Reg;

/// Register names for tracing and the device model.
pub mod regs {
    hw::regs! {
        /// Common, PCS, TX and RX registers. Lanes are 0x800 apart.
        pub map QMP_V4 {
        /// `QSERDES_COM_CP_CTRL_MODE1`.
        QSERDES_COM_CP_CTRL_MODE1: u32 = 0x010, unordered;
        /// `QSERDES_COM_PLL_RCTRL_MODE1`.
        QSERDES_COM_PLL_RCTRL_MODE1: u32 = 0x014, unordered;
        /// `QSERDES_COM_PLL_CCTRL_MODE1`.
        QSERDES_COM_PLL_CCTRL_MODE1: u32 = 0x018, unordered;
        /// `QSERDES_COM_LOCK_CMP1_MODE1`.
        QSERDES_COM_LOCK_CMP1_MODE1: u32 = 0x020, unordered;
        /// `QSERDES_COM_LOCK_CMP2_MODE1`.
        QSERDES_COM_LOCK_CMP2_MODE1: u32 = 0x024, unordered;
        /// `QSERDES_COM_DEC_START_MODE1`.
        QSERDES_COM_DEC_START_MODE1: u32 = 0x028, unordered;
        /// `QSERDES_COM_HSCLK_SEL_1`.
        QSERDES_COM_HSCLK_SEL_1: u32 = 0x03c, unordered;
        /// `QSERDES_COM_BIN_VCOCAL_CMP_CODE1_MODE1`.
        QSERDES_COM_BIN_VCOCAL_CMP_CODE1_MODE1: u32 = 0x050, unordered;
        /// `QSERDES_COM_BIN_VCOCAL_CMP_CODE2_MODE1`.
        QSERDES_COM_BIN_VCOCAL_CMP_CODE2_MODE1: u32 = 0x054, unordered;
        /// `QSERDES_COM_BIN_VCOCAL_CMP_CODE1_MODE0`.
        QSERDES_COM_BIN_VCOCAL_CMP_CODE1_MODE0: u32 = 0x058, unordered;
        /// `QSERDES_COM_BIN_VCOCAL_CMP_CODE2_MODE0`.
        QSERDES_COM_BIN_VCOCAL_CMP_CODE2_MODE0: u32 = 0x05c, unordered;
        /// `QSERDES_COM_CP_CTRL_MODE0`.
        QSERDES_COM_CP_CTRL_MODE0: u32 = 0x070, unordered;
        /// `QSERDES_COM_PLL_RCTRL_MODE0`.
        QSERDES_COM_PLL_RCTRL_MODE0: u32 = 0x074, unordered;
        /// `QSERDES_COM_PLL_CCTRL_MODE0`.
        QSERDES_COM_PLL_CCTRL_MODE0: u32 = 0x078, unordered;
        /// `QSERDES_COM_LOCK_CMP1_MODE0`.
        QSERDES_COM_LOCK_CMP1_MODE0: u32 = 0x080, unordered;
        /// `QSERDES_COM_LOCK_CMP2_MODE0`.
        QSERDES_COM_LOCK_CMP2_MODE0: u32 = 0x084, unordered;
        /// `QSERDES_COM_DEC_START_MODE0`.
        QSERDES_COM_DEC_START_MODE0: u32 = 0x088, unordered;
        /// `QSERDES_COM_HSCLK_HS_SWITCH_SEL_1`.
        QSERDES_COM_HSCLK_HS_SWITCH_SEL_1: u32 = 0x09c, unordered;
        /// `QSERDES_COM_PLL_IVCO`.
        QSERDES_COM_PLL_IVCO: u32 = 0x0f4, unordered;
        /// `QSERDES_COM_PLL_IVCO_MODE1`.
        QSERDES_COM_PLL_IVCO_MODE1: u32 = 0x0f8, unordered;
        /// `QSERDES_COM_CMN_IETRIM`.
        QSERDES_COM_CMN_IETRIM: u32 = 0x0fc, unordered;
        /// `QSERDES_COM_CMN_IPTRIM`.
        QSERDES_COM_CMN_IPTRIM: u32 = 0x100, unordered;
        /// `QSERDES_COM_SYSCLK_EN_SEL`.
        QSERDES_COM_SYSCLK_EN_SEL: u32 = 0x110, unordered;
        /// `QSERDES_COM_LOCK_CMP_EN`.
        QSERDES_COM_LOCK_CMP_EN: u32 = 0x120, unordered;
        /// `QSERDES_COM_LOCK_CMP_CFG`.
        QSERDES_COM_LOCK_CMP_CFG: u32 = 0x124, unordered;
        /// `QSERDES_COM_VCO_TUNE_CTRL`.
        QSERDES_COM_VCO_TUNE_CTRL: u32 = 0x13c, unordered;
        /// `QSERDES_COM_VCO_TUNE_MAP`.
        QSERDES_COM_VCO_TUNE_MAP: u32 = 0x140, unordered;
        /// `QSERDES_COM_CMN_CONFIG_1`.
        QSERDES_COM_CMN_CONFIG_1: u32 = 0x174, unordered;
        /// `QSERDES_COM_ADAPTIVE_ANALOG_CONFIG`.
        QSERDES_COM_ADAPTIVE_ANALOG_CONFIG: u32 = 0x268, unordered;
        /// `QSERDES_COM_CP_CTRL_ADAPTIVE_MODE0`.
        QSERDES_COM_CP_CTRL_ADAPTIVE_MODE0: u32 = 0x26c, unordered;
        /// `QSERDES_COM_PLL_RCCTRL_ADAPTIVE_MODE0`.
        QSERDES_COM_PLL_RCCTRL_ADAPTIVE_MODE0: u32 = 0x270, unordered;
        /// `QSERDES_COM_PLL_CCTRL_ADAPTIVE_MODE0`.
        QSERDES_COM_PLL_CCTRL_ADAPTIVE_MODE0: u32 = 0x274, unordered;
        /// `QSERDES_COM_CP_CTRL_ADAPTIVE_MODE1`.
        QSERDES_COM_CP_CTRL_ADAPTIVE_MODE1: u32 = 0x278, unordered;
        /// `QSERDES_COM_PLL_RCCTRL_ADAPTIVE_MODE1`.
        QSERDES_COM_PLL_RCCTRL_ADAPTIVE_MODE1: u32 = 0x27c, unordered;
        /// `QSERDES_COM_PLL_CCTRL_ADAPTIVE_MODE1`.
        QSERDES_COM_PLL_CCTRL_ADAPTIVE_MODE1: u32 = 0x280, unordered;
        /// `UFS_PHY_PHY_START`.
        UFS_PHY_PHY_START: u32 = 0x400, unordered;
        /// `UFS_PHY_POWER_DOWN_CONTROL`.
        UFS_PHY_POWER_DOWN_CONTROL: u32 = 0x404, unordered;
        /// `UFS_PHY_SW_RESET`.
        UFS_PHY_SW_RESET: u32 = 0x408, unordered;
        /// `UFS_PHY_PCS_CTRL1`.
        UFS_PHY_PCS_CTRL1: u32 = 0x420, unordered;
        /// `UFS_PHY_PLL_CNTL`.
        UFS_PHY_PLL_CNTL: u32 = 0x42c, unordered;
        /// `UFS_PHY_TX_LARGE_AMP_DRV_LVL`.
        UFS_PHY_TX_LARGE_AMP_DRV_LVL: u32 = 0x430, unordered;
        /// `UFS_PHY_TX_HSGEAR_CAPABILITY`.
        UFS_PHY_TX_HSGEAR_CAPABILITY: u32 = 0x474, unordered;
        /// `UFS_PHY_RX_HSGEAR_CAPABILITY`.
        UFS_PHY_RX_HSGEAR_CAPABILITY: u32 = 0x4bc, unordered;
        /// `UFS_PHY_RX_HS_G5_SYNC_LENGTH_CAPABILITY`.
        UFS_PHY_RX_HS_G5_SYNC_LENGTH_CAPABILITY: u32 = 0x52c, unordered;
        /// `UFS_PHY_RX_EYEMON_VOLTAGE_MAX_STEPS_CAPABILITY`.
        UFS_PHY_RX_EYEMON_VOLTAGE_MAX_STEPS_CAPABILITY: u32 = 0x550, unordered;
        /// `UFS_PHY_RX_EYEMON_VOLTAGE_MAX_OFFSET_CAPABILITY`.
        UFS_PHY_RX_EYEMON_VOLTAGE_MAX_OFFSET_CAPABILITY: u32 = 0x554, unordered;
        /// `UFS_PHY_LINECFG_DISABLE`.
        UFS_PHY_LINECFG_DISABLE: u32 = 0x57c, unordered;
        /// `UFS_PHY_RX_SIGDET_CTRL2`.
        UFS_PHY_RX_SIGDET_CTRL2: u32 = 0x58c, unordered;
        /// `UFS_PHY_PCS_READY_STATUS`.
        UFS_PHY_PCS_READY_STATUS: u32 = 0x5a8, unordered;
        /// `UFS_PHY_TX_MID_TERM_CTRL1`.
        UFS_PHY_TX_MID_TERM_CTRL1: u32 = 0x5f4, unordered;
        /// `UFS_PHY_MULTI_LANE_CTRL1`.
        UFS_PHY_MULTI_LANE_CTRL1: u32 = 0x5fc, unordered;
        /// `UFS_PHY_RX_HSG5_SYNC_WAIT_TIME`.
        UFS_PHY_RX_HSG5_SYNC_WAIT_TIME: u32 = 0x620, unordered;
        /// `UFS_PHY_TX_POST_EMP_LVL_S4`.
        UFS_PHY_TX_POST_EMP_LVL_S4: u32 = 0x640, unordered;
        /// `UFS_PHY_TX_POST_EMP_LVL_S5`.
        UFS_PHY_TX_POST_EMP_LVL_S5: u32 = 0x644, unordered;
        /// `UFS_PHY_TX_POST_EMP_LVL_S6`.
        UFS_PHY_TX_POST_EMP_LVL_S6: u32 = 0x648, unordered;
        /// `UFS_PHY_TX_POST_EMP_LVL_S7`.
        UFS_PHY_TX_POST_EMP_LVL_S7: u32 = 0x64c, unordered;
        /// `UFS_PHY_TX_POST_EMP_G4_G5`.
        UFS_PHY_TX_POST_EMP_G4_G5: u32 = 0x678, unordered;
        /// `QSERDES_TX_RES_CODE_LANE_OFFSET_TX`.
        QSERDES_TX_RES_CODE_LANE_OFFSET_TX: u32 = 0x1030, array(2, 0x800), unordered;
        /// `QSERDES_TX_RES_CODE_LANE_OFFSET_RX`.
        QSERDES_TX_RES_CODE_LANE_OFFSET_RX: u32 = 0x1034, array(2, 0x800), unordered;
        /// `QSERDES_TX_LANE_MODE_1`.
        QSERDES_TX_LANE_MODE_1: u32 = 0x107c, array(2, 0x800), unordered;
        /// `QSERDES_RX_UCDR_FASTLOCK_FO_GAIN_RATE4`.
        QSERDES_RX_UCDR_FASTLOCK_FO_GAIN_RATE4: u32 = 0x1210, array(2, 0x800), unordered;
        /// `QSERDES_RX_UCDR_FASTLOCK_SO_GAIN_RATE4`.
        QSERDES_RX_UCDR_FASTLOCK_SO_GAIN_RATE4: u32 = 0x1224, array(2, 0x800), unordered;
        /// `QSERDES_RX_UCDR_SO_SATURATION`.
        QSERDES_RX_UCDR_SO_SATURATION: u32 = 0x1228, array(2, 0x800), unordered;
        /// `QSERDES_RX_UCDR_FASTLOCK_COUNT_HIGH_RATE4`.
        QSERDES_RX_UCDR_FASTLOCK_COUNT_HIGH_RATE4: u32 = 0x1254, array(2, 0x800), unordered;
        /// `QSERDES_RX_UCDR_PI_CTRL1`.
        QSERDES_RX_UCDR_PI_CTRL1: u32 = 0x1258, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_TERM_BW_CTRL0`.
        QSERDES_RX_RX_TERM_BW_CTRL0: u32 = 0x12c4, array(2, 0x800), unordered;
        /// `QSERDES_RX_UCDR_FO_GAIN_RATE2`.
        QSERDES_RX_UCDR_FO_GAIN_RATE2: u32 = 0x12d4, array(2, 0x800), unordered;
        /// `QSERDES_RX_UCDR_FO_GAIN_RATE4`.
        QSERDES_RX_UCDR_FO_GAIN_RATE4: u32 = 0x12dc, array(2, 0x800), unordered;
        /// `QSERDES_RX_UCDR_SO_GAIN_RATE4`.
        QSERDES_RX_UCDR_SO_GAIN_RATE4: u32 = 0x12f0, array(2, 0x800), unordered;
        /// `QSERDES_RX_UCDR_PI_CONTROLS`.
        QSERDES_RX_UCDR_PI_CONTROLS: u32 = 0x12f4, array(2, 0x800), unordered;
        /// `QSERDES_RX_VGA_CAL_MAN_VAL`.
        QSERDES_RX_VGA_CAL_MAN_VAL: u32 = 0x1378, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_EQU_ADAPTOR_CNTRL4`.
        QSERDES_RX_RX_EQU_ADAPTOR_CNTRL4: u32 = 0x13b4, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_EQ_OFFSET_ADAPTOR_CNTRL1`.
        QSERDES_RX_RX_EQ_OFFSET_ADAPTOR_CNTRL1: u32 = 0x13cc, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_OFFSET_ADAPTOR_CNTRL3`.
        QSERDES_RX_RX_OFFSET_ADAPTOR_CNTRL3: u32 = 0x13d4, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_INTERFACE_MODE`.
        QSERDES_RX_RX_INTERFACE_MODE: u32 = 0x13f0, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE_0_1_B0`.
        QSERDES_RX_RX_MODE_RATE_0_1_B0: u32 = 0x1418, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE_0_1_B1`.
        QSERDES_RX_RX_MODE_RATE_0_1_B1: u32 = 0x141c, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE_0_1_B2`.
        QSERDES_RX_RX_MODE_RATE_0_1_B2: u32 = 0x1420, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE_0_1_B3`.
        QSERDES_RX_RX_MODE_RATE_0_1_B3: u32 = 0x1424, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE_0_1_B4`.
        QSERDES_RX_RX_MODE_RATE_0_1_B4: u32 = 0x1428, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE_0_1_B6`.
        QSERDES_RX_RX_MODE_RATE_0_1_B6: u32 = 0x1430, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE_0_1_B7`.
        QSERDES_RX_RX_MODE_RATE_0_1_B7: u32 = 0x1434, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE2_B3`.
        QSERDES_RX_RX_MODE_RATE2_B3: u32 = 0x1448, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE2_B6`.
        QSERDES_RX_RX_MODE_RATE2_B6: u32 = 0x1454, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE2_B7`.
        QSERDES_RX_RX_MODE_RATE2_B7: u32 = 0x1458, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE3_B0`.
        QSERDES_RX_RX_MODE_RATE3_B0: u32 = 0x1460, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE3_B1`.
        QSERDES_RX_RX_MODE_RATE3_B1: u32 = 0x1464, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE3_B2`.
        QSERDES_RX_RX_MODE_RATE3_B2: u32 = 0x1468, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE3_B3`.
        QSERDES_RX_RX_MODE_RATE3_B3: u32 = 0x146c, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE3_B4`.
        QSERDES_RX_RX_MODE_RATE3_B4: u32 = 0x1470, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE3_B5`.
        QSERDES_RX_RX_MODE_RATE3_B5: u32 = 0x1474, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE3_B7`.
        QSERDES_RX_RX_MODE_RATE3_B7: u32 = 0x147c, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE3_B8`.
        QSERDES_RX_RX_MODE_RATE3_B8: u32 = 0x1480, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SA_B0`.
        QSERDES_RX_RX_MODE_RATE4_SA_B0: u32 = 0x1484, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SA_B1`.
        QSERDES_RX_RX_MODE_RATE4_SA_B1: u32 = 0x1488, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SA_B2`.
        QSERDES_RX_RX_MODE_RATE4_SA_B2: u32 = 0x148c, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SA_B3`.
        QSERDES_RX_RX_MODE_RATE4_SA_B3: u32 = 0x1490, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SA_B4`.
        QSERDES_RX_RX_MODE_RATE4_SA_B4: u32 = 0x1494, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SA_B5`.
        QSERDES_RX_RX_MODE_RATE4_SA_B5: u32 = 0x1498, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SA_B6`.
        QSERDES_RX_RX_MODE_RATE4_SA_B6: u32 = 0x149c, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SA_B7`.
        QSERDES_RX_RX_MODE_RATE4_SA_B7: u32 = 0x14a0, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SB_B0`.
        QSERDES_RX_RX_MODE_RATE4_SB_B0: u32 = 0x14a8, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SB_B1`.
        QSERDES_RX_RX_MODE_RATE4_SB_B1: u32 = 0x14ac, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SB_B2`.
        QSERDES_RX_RX_MODE_RATE4_SB_B2: u32 = 0x14b0, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SB_B3`.
        QSERDES_RX_RX_MODE_RATE4_SB_B3: u32 = 0x14b4, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SB_B4`.
        QSERDES_RX_RX_MODE_RATE4_SB_B4: u32 = 0x14b8, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SB_B5`.
        QSERDES_RX_RX_MODE_RATE4_SB_B5: u32 = 0x14bc, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SB_B6`.
        QSERDES_RX_RX_MODE_RATE4_SB_B6: u32 = 0x14c0, array(2, 0x800), unordered;
        /// `QSERDES_RX_RX_MODE_RATE4_SB_B7`.
        QSERDES_RX_RX_MODE_RATE4_SB_B7: u32 = 0x14c4, array(2, 0x800), unordered;
        /// `QSERDES_RX_DLL0_FTUNE_CTRL`.
        QSERDES_RX_DLL0_FTUNE_CTRL: u32 = 0x1548, array(2, 0x800), unordered;
        /// `QSERDES_RX_SIGDET_CAL_TRIM`.
        QSERDES_RX_SIGDET_CAL_TRIM: u32 = 0x1580, array(2, 0x800), unordered;
        }
    }
    /// `QSERDES_RX_INTERFACE_MODE_CLOCK_EDGE_BIT`.
    pub const CLOCK_EDGE: u32 = 1 << 6;
    /// `TX_POST_EMP_MODE_1 | TX_POST_EMP_SETTING_HSG5_4`: 3.5 dB at HS-G5,
    /// the default at HS-G4.
    pub const DEEMPHASIS: u32 = 0x48;
}
use regs as r;

/// `phy_cal_table_rate_A_g5`, also the base for HS-G4.
pub(super) const COMMON: &[(Reg<u32>, u8)] = &[
    (r::UFS_PHY_POWER_DOWN_CONTROL, 0x01),
    (r::UFS_PHY_MULTI_LANE_CTRL1, 0x0a),
    (r::QSERDES_COM_SYSCLK_EN_SEL, 0xd9),
    (r::QSERDES_COM_CMN_CONFIG_1, 0x16),
    (r::QSERDES_COM_HSCLK_SEL_1, 0x11),
    (r::QSERDES_COM_HSCLK_HS_SWITCH_SEL_1, 0x00),
    (r::QSERDES_COM_LOCK_CMP_EN, 0x01),
    (r::QSERDES_COM_LOCK_CMP_CFG, 0x60),
    (r::QSERDES_COM_PLL_IVCO, 0x1f),
    (r::QSERDES_COM_PLL_IVCO_MODE1, 0x1f),
    (r::QSERDES_COM_CMN_IETRIM, 0x07),
    (r::QSERDES_COM_CMN_IPTRIM, 0x20),
    (r::QSERDES_COM_VCO_TUNE_MAP, 0x04),
    (r::QSERDES_COM_VCO_TUNE_CTRL, 0x40),
    (r::QSERDES_COM_ADAPTIVE_ANALOG_CONFIG, 0x06),
    (r::QSERDES_COM_DEC_START_MODE0, 0x41),
    (r::QSERDES_COM_CP_CTRL_MODE0, 0x06),
    (r::QSERDES_COM_PLL_RCTRL_MODE0, 0x18),
    (r::QSERDES_COM_PLL_CCTRL_MODE0, 0x14),
    (r::QSERDES_COM_CP_CTRL_ADAPTIVE_MODE0, 0x06),
    (r::QSERDES_COM_PLL_RCCTRL_ADAPTIVE_MODE0, 0x18),
    (r::QSERDES_COM_PLL_CCTRL_ADAPTIVE_MODE0, 0x14),
    (r::QSERDES_COM_LOCK_CMP1_MODE0, 0x7f),
    (r::QSERDES_COM_LOCK_CMP2_MODE0, 0x06),
    (r::QSERDES_COM_BIN_VCOCAL_CMP_CODE1_MODE0, 0x92),
    (r::QSERDES_COM_BIN_VCOCAL_CMP_CODE2_MODE0, 0x1e),
    (r::QSERDES_COM_DEC_START_MODE1, 0x4c),
    (r::QSERDES_COM_CP_CTRL_MODE1, 0x06),
    (r::QSERDES_COM_PLL_RCTRL_MODE1, 0x18),
    (r::QSERDES_COM_PLL_CCTRL_MODE1, 0x14),
    (r::QSERDES_COM_CP_CTRL_ADAPTIVE_MODE1, 0x06),
    (r::QSERDES_COM_PLL_RCCTRL_ADAPTIVE_MODE1, 0x18),
    (r::QSERDES_COM_PLL_CCTRL_ADAPTIVE_MODE1, 0x14),
    (r::QSERDES_COM_LOCK_CMP1_MODE1, 0x99),
    (r::QSERDES_COM_LOCK_CMP2_MODE1, 0x07),
    (r::QSERDES_COM_BIN_VCOCAL_CMP_CODE1_MODE1, 0xbe),
    (r::QSERDES_COM_BIN_VCOCAL_CMP_CODE2_MODE1, 0x23),
    (r::QSERDES_TX_LANE_MODE_1, 0x00),
    (r::QSERDES_TX_RES_CODE_LANE_OFFSET_TX, 0x07),
    (r::QSERDES_TX_RES_CODE_LANE_OFFSET_RX, 0x17),
    (r::QSERDES_RX_UCDR_FO_GAIN_RATE2, 0x0c),
    (r::QSERDES_RX_UCDR_FO_GAIN_RATE4, 0x0c),
    (r::QSERDES_RX_UCDR_SO_GAIN_RATE4, 0x04),
    (r::QSERDES_RX_RX_EQ_OFFSET_ADAPTOR_CNTRL1, 0x14),
    (r::QSERDES_RX_UCDR_PI_CONTROLS, 0x07),
    (r::QSERDES_RX_RX_OFFSET_ADAPTOR_CNTRL3, 0x0e),
    (r::QSERDES_RX_UCDR_FASTLOCK_COUNT_HIGH_RATE4, 0x02),
    (r::QSERDES_RX_UCDR_FASTLOCK_FO_GAIN_RATE4, 0x1c),
    (r::QSERDES_RX_UCDR_FASTLOCK_SO_GAIN_RATE4, 0x06),
    (r::QSERDES_RX_VGA_CAL_MAN_VAL, 0x8e),
    (r::QSERDES_RX_RX_EQU_ADAPTOR_CNTRL4, 0x0f),
    (r::QSERDES_RX_RX_MODE_RATE_0_1_B0, 0xce),
    (r::QSERDES_RX_RX_MODE_RATE_0_1_B1, 0xce),
    (r::QSERDES_RX_RX_MODE_RATE_0_1_B2, 0x18),
    (r::QSERDES_RX_RX_MODE_RATE_0_1_B3, 0x1a),
    (r::QSERDES_RX_RX_MODE_RATE_0_1_B4, 0x0f),
    (r::QSERDES_RX_RX_MODE_RATE_0_1_B6, 0x60),
    (r::QSERDES_RX_RX_MODE_RATE_0_1_B7, 0x62),
    (r::QSERDES_RX_RX_MODE_RATE2_B3, 0x9a),
    (r::QSERDES_RX_RX_MODE_RATE2_B6, 0xe2),
    (r::QSERDES_RX_RX_MODE_RATE2_B7, 0x06),
    (r::QSERDES_RX_RX_MODE_RATE3_B0, 0x1b),
    (r::QSERDES_RX_RX_MODE_RATE3_B1, 0x1b),
    (r::QSERDES_RX_RX_MODE_RATE3_B2, 0x98),
    (r::QSERDES_RX_RX_MODE_RATE3_B3, 0x9b),
    (r::QSERDES_RX_RX_MODE_RATE3_B4, 0x2a),
    (r::QSERDES_RX_RX_MODE_RATE3_B5, 0x12),
    (r::QSERDES_RX_RX_MODE_RATE3_B7, 0x06),
    (r::QSERDES_RX_RX_MODE_RATE3_B8, 0x01),
    (r::QSERDES_RX_RX_MODE_RATE4_SA_B0, 0x93),
    (r::QSERDES_RX_RX_MODE_RATE4_SA_B1, 0x93),
    (r::QSERDES_RX_RX_MODE_RATE4_SA_B2, 0x60),
    (r::QSERDES_RX_RX_MODE_RATE4_SA_B3, 0x99),
    (r::QSERDES_RX_RX_MODE_RATE4_SA_B4, 0x5f),
    (r::QSERDES_RX_RX_MODE_RATE4_SA_B5, 0x92),
    (r::QSERDES_RX_RX_MODE_RATE4_SA_B6, 0xe3),
    (r::QSERDES_RX_RX_MODE_RATE4_SA_B7, 0x06),
    (r::QSERDES_RX_RX_MODE_RATE4_SB_B0, 0x9b),
    (r::QSERDES_RX_RX_MODE_RATE4_SB_B1, 0x9b),
    (r::QSERDES_RX_RX_MODE_RATE4_SB_B2, 0x60),
    (r::QSERDES_RX_RX_MODE_RATE4_SB_B3, 0x99),
    (r::QSERDES_RX_RX_MODE_RATE4_SB_B4, 0x5f),
    (r::QSERDES_RX_RX_MODE_RATE4_SB_B5, 0x92),
    (r::QSERDES_RX_RX_MODE_RATE4_SB_B6, 0xfb),
    (r::QSERDES_RX_RX_MODE_RATE4_SB_B7, 0x06),
    (r::QSERDES_RX_UCDR_SO_SATURATION, 0x1f),
    (r::QSERDES_RX_UCDR_PI_CTRL1, 0x94),
    (r::QSERDES_RX_RX_TERM_BW_CTRL0, 0xfa),
    (r::QSERDES_RX_DLL0_FTUNE_CTRL, 0x30),
    (r::QSERDES_RX_SIGDET_CAL_TRIM, 0x77),
    (r::UFS_PHY_TX_MID_TERM_CTRL1, 0x43),
    (r::UFS_PHY_PCS_CTRL1, 0x40),
    (r::UFS_PHY_PLL_CNTL, 0x33),
    (r::UFS_PHY_TX_HSGEAR_CAPABILITY, 0x05),
    (r::UFS_PHY_RX_HSGEAR_CAPABILITY, 0x05),
    (r::UFS_PHY_TX_LARGE_AMP_DRV_LVL, 0x0f),
    (r::UFS_PHY_RX_SIGDET_CTRL2, 0x68),
    (r::UFS_PHY_RX_HS_G5_SYNC_LENGTH_CAPABILITY, 0x4d),
    (r::UFS_PHY_RX_HSG5_SYNC_WAIT_TIME, 0x9e),
    (r::UFS_PHY_TX_POST_EMP_LVL_S4, 0x0e),
    (r::UFS_PHY_TX_POST_EMP_LVL_S5, 0x12),
    (r::UFS_PHY_TX_POST_EMP_LVL_S6, 0x15),
    (r::UFS_PHY_TX_POST_EMP_LVL_S7, 0x19),
    (r::UFS_PHY_TX_POST_EMP_G4_G5, 0x08),
    (r::UFS_PHY_RX_EYEMON_VOLTAGE_MAX_STEPS_CAPABILITY, 0x3f),
    (r::UFS_PHY_RX_EYEMON_VOLTAGE_MAX_OFFSET_CAPABILITY, 0x18),
];

/// `phy_cal_table_rate_A_g4`: advertise one gear less.
pub(super) const GEAR4: &[(Reg<u32>, u8)] = &[
    (r::UFS_PHY_TX_HSGEAR_CAPABILITY, 0x04),
    (r::UFS_PHY_RX_HSGEAR_CAPABILITY, 0x04),
];
/// `phy_cal_table_2nd_lane`.
pub(super) const TWO_LANES: &[(Reg<u32>, u8)] = &[(r::UFS_PHY_MULTI_LANE_CTRL1, 0x02)];
/// `phy_cal_table_rate_B`.
pub(super) const RATE_B: &[(Reg<u32>, u8)] = &[(r::UFS_PHY_PCS_CTRL1, 0x41)];
