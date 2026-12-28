//! QMP v3 common, two USB lane banks, PCS and DisplayPort registers.
//! Linux `qmp_combo_offsets_v3`, `phy-qcom-qmp-*-v3.h` and
//! `phy-msm-ssusb-qmp.c`. Offsets are relative to the common block.

/// Distance between parallel A/B lane banks.
pub const LANE_STRIDE: usize = 0x400;
/// QMP v3 dual-protocol window size.
pub const SIZE: usize = 0x3000;

hw::regs! {
    /// Composite QMP v3 register map.
    pub map QMP {
        /// Protocol selection.
        DP_COM_PHY_MODE_CTRL: u32 = 0x0000, unordered;
        /// Common logic software reset.
        DP_COM_SW_RESET: u32 = 0x0004, unordered;
        /// Common logic active-low power down.
        DP_COM_POWER_DOWN_CTRL: u32 = 0x0008, unordered;
        /// Lane register access control.
        DP_COM_SWI_CTRL: u32 = 0x000c, unordered;
        /// Port-select override.
        DP_COM_TYPEC_CTRL: u32 = 0x0010, unordered;
        /// DP and USB reset override multiplexers.
        DP_COM_RESET_OVRD_CTRL: u32 = 0x001c, unordered;
        /// Raw hardware orientation.
        DP_COM_TYPEC_STATUS: u32 = 0x0020, unordered;
        /// `QSERDES_V3_COM_SSC_EN_CENTER`.
        COM_SSC_EN_CENTER: u32 = 0x1010, unordered;
        /// `QSERDES_V3_COM_SSC_ADJ_PER1`.
        COM_SSC_ADJ_PER1: u32 = 0x1014, unordered;
        /// `QSERDES_V3_COM_SSC_ADJ_PER2`.
        COM_SSC_ADJ_PER2: u32 = 0x1018, unordered;
        /// `QSERDES_V3_COM_SSC_PER1`.
        COM_SSC_PER1: u32 = 0x101c, unordered;
        /// `QSERDES_V3_COM_SSC_PER2`.
        COM_SSC_PER2: u32 = 0x1020, unordered;
        /// `QSERDES_V3_COM_SSC_STEP_SIZE1`.
        COM_SSC_STEP_SIZE1: u32 = 0x1024, unordered;
        /// `QSERDES_V3_COM_SSC_STEP_SIZE2`.
        COM_SSC_STEP_SIZE2: u32 = 0x1028, unordered;
        /// `QSERDES_V3_COM_BIAS_EN_CLKBUFLR_EN`.
        COM_BIAS_EN_CLKBUFLR_EN: u32 = 0x1034, unordered;
        /// `QSERDES_V3_COM_SYS_CLK_CTRL`.
        COM_SYS_CLK_CTRL: u32 = 0x103c, unordered;
        /// `QSERDES_V3_COM_SYSCLK_BUF_ENABLE`.
        COM_SYSCLK_BUF_ENABLE: u32 = 0x1040, unordered;
        /// `QSERDES_V3_COM_PLL_IVCO`.
        COM_PLL_IVCO: u32 = 0x1048, unordered;
        /// `QSERDES_V3_COM_CP_CTRL_MODE0`.
        COM_CP_CTRL_MODE0: u32 = 0x1060, unordered;
        /// `QSERDES_V3_COM_PLL_RCTRL_MODE0`.
        COM_PLL_RCTRL_MODE0: u32 = 0x1068, unordered;
        /// `QSERDES_V3_COM_PLL_CCTRL_MODE0`.
        COM_PLL_CCTRL_MODE0: u32 = 0x1070, unordered;
        /// `QSERDES_V3_COM_SYSCLK_EN_SEL`.
        COM_SYSCLK_EN_SEL: u32 = 0x1080, unordered;
        /// `QSERDES_V3_COM_RESETSM_CNTRL2`.
        COM_RESETSM_CNTRL2: u32 = 0x108c, unordered;
        /// `QSERDES_V3_COM_LOCK_CMP_EN`.
        COM_LOCK_CMP_EN: u32 = 0x1090, unordered;
        /// `QSERDES_V3_COM_LOCK_CMP_CFG`.
        COM_LOCK_CMP_CFG: u32 = 0x1094, unordered;
        /// `QSERDES_V3_COM_LOCK_CMP1_MODE0`.
        COM_LOCK_CMP1_MODE0: u32 = 0x1098, unordered;
        /// `QSERDES_V3_COM_LOCK_CMP2_MODE0`.
        COM_LOCK_CMP2_MODE0: u32 = 0x109c, unordered;
        /// `QSERDES_V3_COM_LOCK_CMP3_MODE0`.
        COM_LOCK_CMP3_MODE0: u32 = 0x10a0, unordered;
        /// `QSERDES_V3_COM_DEC_START_MODE0`.
        COM_DEC_START_MODE0: u32 = 0x10b0, unordered;
        /// `QSERDES_V3_COM_DIV_FRAC_START1_MODE0`.
        COM_DIV_FRAC_START1_MODE0: u32 = 0x10b8, unordered;
        /// `QSERDES_V3_COM_DIV_FRAC_START2_MODE0`.
        COM_DIV_FRAC_START2_MODE0: u32 = 0x10bc, unordered;
        /// `QSERDES_V3_COM_DIV_FRAC_START3_MODE0`.
        COM_DIV_FRAC_START3_MODE0: u32 = 0x10c0, unordered;
        /// `QSERDES_V3_COM_INTEGLOOP_GAIN0_MODE0`.
        COM_INTEGLOOP_GAIN0_MODE0: u32 = 0x10d8, unordered;
        /// `QSERDES_V3_COM_INTEGLOOP_GAIN1_MODE0`.
        COM_INTEGLOOP_GAIN1_MODE0: u32 = 0x10dc, unordered;
        /// `QSERDES_V3_COM_VCO_TUNE_MAP`.
        COM_VCO_TUNE_MAP: u32 = 0x10f0, unordered;
        /// `QSERDES_V3_COM_VCO_TUNE1_MODE0`.
        COM_VCO_TUNE1_MODE0: u32 = 0x10f4, unordered;
        /// `QSERDES_V3_COM_VCO_TUNE2_MODE0`.
        COM_VCO_TUNE2_MODE0: u32 = 0x10f8, unordered;
        /// `QSERDES_V3_COM_CLK_SELECT`.
        COM_CLK_SELECT: u32 = 0x1138, unordered;
        /// `QSERDES_V3_COM_HSCLK_SEL`.
        COM_HSCLK_SEL: u32 = 0x113c, unordered;
        /// `QSERDES_V3_COM_CORECLK_DIV_MODE0`.
        COM_CORECLK_DIV_MODE0: u32 = 0x1148, unordered;
        /// `QSERDES_V3_COM_CORE_CLK_EN`.
        COM_CORE_CLK_EN: u32 = 0x1154, unordered;
        /// `QSERDES_V3_COM_CMN_CONFIG`.
        COM_CMN_CONFIG: u32 = 0x115c, unordered;
        /// `QSERDES_V3_COM_SVS_MODE_CLK_SEL`.
        COM_SVS_MODE_CLK_SEL: u32 = 0x1164, unordered;
        /// `QSERDES_V3_TX_RES_CODE_LANE_OFFSET_TX` in lane banks A and B.
        TX_RES_CODE_LANE_OFFSET_TX: u32 = 0x1244, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_RES_CODE_LANE_OFFSET_RX` in lane banks A and B.
        TX_RES_CODE_LANE_OFFSET_RX: u32 = 0x1248, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_HIGHZ_DRVR_EN` in lane banks A and B.
        TX_HIGHZ_DRVR_EN: u32 = 0x1260, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_LANE_MODE_1` in lane banks A and B.
        TX_LANE_MODE_1: u32 = 0x128c, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_RCV_DETECT_LVL_2` in lane banks A and B.
        TX_RCV_DETECT_LVL_2: u32 = 0x12a4, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_RX_UCDR_FASTLOCK_FO_GAIN` in lane banks A and B.
        RX_UCDR_FASTLOCK_FO_GAIN: u32 = 0x1430, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_RX_UCDR_SO_SATURATION_AND_ENABLE` in lane banks A and B.
        RX_UCDR_SO_SATURATION_AND_ENABLE: u32 = 0x1434, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_RX_RX_EQU_ADAPTOR_CNTRL2` in lane banks A and B.
        RX_RX_EQU_ADAPTOR_CNTRL2: u32 = 0x14d4, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_RX_RX_EQU_ADAPTOR_CNTRL3` in lane banks A and B.
        RX_RX_EQU_ADAPTOR_CNTRL3: u32 = 0x14d8, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_RX_RX_EQU_ADAPTOR_CNTRL4` in lane banks A and B.
        RX_RX_EQU_ADAPTOR_CNTRL4: u32 = 0x14dc, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_RX_RX_EQ_OFFSET_ADAPTOR_CNTRL1` in lane banks A and B.
        RX_RX_EQ_OFFSET_ADAPTOR_CNTRL1: u32 = 0x14f8, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_RX_RX_OFFSET_ADAPTOR_CNTRL2` in lane banks A and B.
        RX_RX_OFFSET_ADAPTOR_CNTRL2: u32 = 0x14fc, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_RX_SIGDET_CNTRL` in lane banks A and B.
        RX_SIGDET_CNTRL: u32 = 0x1504, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_RX_SIGDET_DEGLITCH_CNTRL` in lane banks A and B.
        RX_SIGDET_DEGLITCH_CNTRL: u32 = 0x150c, array(2, LANE_STRIDE), unordered;
        /// PCS active-low clamp.
        PCS_MISC_CLAMP_ENABLE: u32 = 0x1a0c, unordered;
        /// USB PCS software reset.
        PCS_SW_RESET: u32 = 0x1c00, unordered;
        /// USB active-low power down.
        PCS_POWER_DOWN_CONTROL: u32 = 0x1c04, unordered;
        /// USB SerDes and PCS starts.
        PCS_START_CONTROL: u32 = 0x1c08, unordered;
        /// `QPHY_V3_PCS_TXMGN_V0`.
        PCS_TXMGN_V0: u32 = 0x1c0c, unordered;
        /// `QPHY_V3_PCS_TXMGN_V1`.
        PCS_TXMGN_V1: u32 = 0x1c10, unordered;
        /// `QPHY_V3_PCS_TXMGN_V2`.
        PCS_TXMGN_V2: u32 = 0x1c14, unordered;
        /// `QPHY_V3_PCS_TXMGN_V3`.
        PCS_TXMGN_V3: u32 = 0x1c18, unordered;
        /// `QPHY_V3_PCS_TXMGN_V4`.
        PCS_TXMGN_V4: u32 = 0x1c1c, unordered;
        /// `QPHY_V3_PCS_TXMGN_LS`.
        PCS_TXMGN_LS: u32 = 0x1c20, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M6DB_V0`.
        PCS_TXDEEMPH_M6DB_V0: u32 = 0x1c24, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M3P5DB_V0`.
        PCS_TXDEEMPH_M3P5DB_V0: u32 = 0x1c28, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M6DB_V1`.
        PCS_TXDEEMPH_M6DB_V1: u32 = 0x1c2c, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M3P5DB_V1`.
        PCS_TXDEEMPH_M3P5DB_V1: u32 = 0x1c30, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M6DB_V2`.
        PCS_TXDEEMPH_M6DB_V2: u32 = 0x1c34, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M3P5DB_V2`.
        PCS_TXDEEMPH_M3P5DB_V2: u32 = 0x1c38, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M6DB_V3`.
        PCS_TXDEEMPH_M6DB_V3: u32 = 0x1c3c, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M3P5DB_V3`.
        PCS_TXDEEMPH_M3P5DB_V3: u32 = 0x1c40, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M6DB_V4`.
        PCS_TXDEEMPH_M6DB_V4: u32 = 0x1c44, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M3P5DB_V4`.
        PCS_TXDEEMPH_M3P5DB_V4: u32 = 0x1c48, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M6DB_LS`.
        PCS_TXDEEMPH_M6DB_LS: u32 = 0x1c4c, unordered;
        /// `QPHY_V3_PCS_TXDEEMPH_M3P5DB_LS`.
        PCS_TXDEEMPH_M3P5DB_LS: u32 = 0x1c50, unordered;
        /// `QPHY_V3_PCS_RATE_SLEW_CNTRL`.
        PCS_RATE_SLEW_CNTRL: u32 = 0x1c5c, unordered;
        /// `QPHY_V3_PCS_POWER_STATE_CONFIG2`.
        PCS_POWER_STATE_CONFIG2: u32 = 0x1c64, unordered;
        /// `QPHY_V3_PCS_RCVR_DTCT_DLY_P1U2_L`.
        PCS_RCVR_DTCT_DLY_P1U2_L: u32 = 0x1c70, unordered;
        /// `QPHY_V3_PCS_RCVR_DTCT_DLY_P1U2_H`.
        PCS_RCVR_DTCT_DLY_P1U2_H: u32 = 0x1c74, unordered;
        /// `QPHY_V3_PCS_RCVR_DTCT_DLY_U3_L`.
        PCS_RCVR_DTCT_DLY_U3_L: u32 = 0x1c78, unordered;
        /// `QPHY_V3_PCS_RCVR_DTCT_DLY_U3_H`.
        PCS_RCVR_DTCT_DLY_U3_H: u32 = 0x1c7c, unordered;
        /// `QPHY_V3_PCS_LOCK_DETECT_CONFIG1`.
        PCS_LOCK_DETECT_CONFIG1: u32 = 0x1c80, unordered;
        /// `QPHY_V3_PCS_LOCK_DETECT_CONFIG2`.
        PCS_LOCK_DETECT_CONFIG2: u32 = 0x1c84, unordered;
        /// `QPHY_V3_PCS_LOCK_DETECT_CONFIG3`.
        PCS_LOCK_DETECT_CONFIG3: u32 = 0x1c88, unordered;
        /// `QPHY_V3_PCS_TSYNC_RSYNC_TIME`.
        PCS_TSYNC_RSYNC_TIME: u32 = 0x1c8c, unordered;
        /// `QPHY_V3_PCS_PWRUP_RESET_DLY_TIME_AUXCLK`.
        PCS_PWRUP_RESET_DLY_TIME_AUXCLK: u32 = 0x1ca0, unordered;
        /// `QPHY_V3_PCS_LFPS_TX_ECSTART_EQTLOCK`.
        PCS_LFPS_TX_ECSTART_EQTLOCK: u32 = 0x1cb0, unordered;
        /// `QPHY_V3_PCS_RXEQTRAINING_WAIT_TIME`.
        PCS_RXEQTRAINING_WAIT_TIME: u32 = 0x1cb8, unordered;
        /// `QPHY_V3_PCS_RXEQTRAINING_RUN_TIME`.
        PCS_RXEQTRAINING_RUN_TIME: u32 = 0x1cbc, unordered;
        /// `QPHY_V3_PCS_FLL_CNTRL1`.
        PCS_FLL_CNTRL1: u32 = 0x1cc4, unordered;
        /// `QPHY_V3_PCS_FLL_CNTRL2`.
        PCS_FLL_CNTRL2: u32 = 0x1cc8, unordered;
        /// `QPHY_V3_PCS_FLL_CNT_VAL_L`.
        PCS_FLL_CNT_VAL_L: u32 = 0x1ccc, unordered;
        /// `QPHY_V3_PCS_FLL_CNT_VAL_H_TOL`.
        PCS_FLL_CNT_VAL_H_TOL: u32 = 0x1cd0, unordered;
        /// `QPHY_V3_PCS_FLL_MAN_CODE`.
        PCS_FLL_MAN_CODE: u32 = 0x1cd4, unordered;
        /// LFPS high detect count.
        PCS_LFPS_DET_HIGH_COUNT_VAL: u32 = 0x1cac, unordered;
        /// Autonomous detection enable and event selection.
        PCS_AUTONOMOUS_MODE_CTRL: u32 = 0x1cd8, unordered;
        /// Pulse 1 then 0 to clear the wake latch.
        PCS_LFPS_RXTERM_IRQ_CLEAR: u32 = 0x1cdc, unordered;
        /// Wake source.
        PCS_LFPS_RXTERM_IRQ_SOURCE_STATUS: u32 = 0x1d70, unordered;
        /// USB readiness.
        PCS_PCS_STATUS: PcsStatus = 0x1d74, unordered;
        /// `QPHY_V3_PCS_RX_SIGDET_LVL`.
        PCS_RX_SIGDET_LVL: u32 = 0x1dd8, unordered;
        /// `QSERDES_V3_COM_BG_TIMER`.
        DP_COM_BG_TIMER: u32 = 0x200c, unordered;
        /// `QSERDES_V3_COM_BIAS_EN_CLKBUFLR_EN`.
        DP_COM_BIAS_EN_CLKBUFLR_EN: u32 = 0x2034, unordered;
        /// `QSERDES_V3_COM_CLK_ENABLE1`.
        DP_COM_CLK_ENABLE1: u32 = 0x2038, unordered;
        /// `QSERDES_V3_COM_SYS_CLK_CTRL`.
        DP_COM_SYS_CLK_CTRL: u32 = 0x203c, unordered;
        /// `QSERDES_V3_COM_SYSCLK_BUF_ENABLE`.
        DP_COM_SYSCLK_BUF_ENABLE: u32 = 0x2040, unordered;
        /// `QSERDES_V3_COM_PLL_IVCO`.
        DP_COM_PLL_IVCO: u32 = 0x2048, unordered;
        /// `QSERDES_V3_COM_CP_CTRL_MODE0`.
        DP_COM_CP_CTRL_MODE0: u32 = 0x2060, unordered;
        /// `QSERDES_V3_COM_PLL_RCTRL_MODE0`.
        DP_COM_PLL_RCTRL_MODE0: u32 = 0x2068, unordered;
        /// `QSERDES_V3_COM_PLL_CCTRL_MODE0`.
        DP_COM_PLL_CCTRL_MODE0: u32 = 0x2070, unordered;
        /// `QSERDES_V3_COM_SYSCLK_EN_SEL`.
        DP_COM_SYSCLK_EN_SEL: u32 = 0x2080, unordered;
        /// Reference generator requests.
        PCS_REFGEN_REQ_CONFIG1: u32 = 0x1e0c, array(3, 4), unordered;
        /// DP SerDes reset sequencer.
        DP_COM_RESETSM_CNTRL: u32 = 0x2088, unordered;
        /// `QSERDES_V3_COM_LOCK_CMP_EN`.
        DP_COM_LOCK_CMP_EN: u32 = 0x2090, unordered;
        /// `QSERDES_V3_COM_LOCK_CMP1_MODE0`.
        DP_COM_LOCK_CMP1_MODE0: u32 = 0x2098, unordered;
        /// `QSERDES_V3_COM_LOCK_CMP2_MODE0`.
        DP_COM_LOCK_CMP2_MODE0: u32 = 0x209c, unordered;
        /// `QSERDES_V3_COM_LOCK_CMP3_MODE0`.
        DP_COM_LOCK_CMP3_MODE0: u32 = 0x20a0, unordered;
        /// `QSERDES_V3_COM_DEC_START_MODE0`.
        DP_COM_DEC_START_MODE0: u32 = 0x20b0, unordered;
        /// `QSERDES_V3_COM_DIV_FRAC_START1_MODE0`.
        DP_COM_DIV_FRAC_START1_MODE0: u32 = 0x20b8, unordered;
        /// `QSERDES_V3_COM_DIV_FRAC_START2_MODE0`.
        DP_COM_DIV_FRAC_START2_MODE0: u32 = 0x20bc, unordered;
        /// `QSERDES_V3_COM_DIV_FRAC_START3_MODE0`.
        DP_COM_DIV_FRAC_START3_MODE0: u32 = 0x20c0, unordered;
        /// `QSERDES_V3_COM_INTEGLOOP_GAIN0_MODE0`.
        DP_COM_INTEGLOOP_GAIN0_MODE0: u32 = 0x20d8, unordered;
        /// `QSERDES_V3_COM_INTEGLOOP_GAIN1_MODE0`.
        DP_COM_INTEGLOOP_GAIN1_MODE0: u32 = 0x20dc, unordered;
        /// `QSERDES_V3_COM_VCO_TUNE_CTRL`.
        DP_COM_VCO_TUNE_CTRL: u32 = 0x20ec, unordered;
        /// `QSERDES_V3_COM_VCO_TUNE_MAP`.
        DP_COM_VCO_TUNE_MAP: u32 = 0x20f0, unordered;
        /// `QSERDES_V3_COM_CLK_SELECT`.
        DP_COM_CLK_SELECT: u32 = 0x2138, unordered;
        /// `QSERDES_V3_COM_HSCLK_SEL`.
        DP_COM_HSCLK_SEL: u32 = 0x213c, unordered;
        /// `QSERDES_V3_COM_CORECLK_DIV_MODE0`.
        DP_COM_CORECLK_DIV_MODE0: u32 = 0x2148, unordered;
        /// `QSERDES_V3_COM_CORE_CLK_EN`.
        DP_COM_CORE_CLK_EN: u32 = 0x2154, unordered;
        /// DP PLL readiness.
        DP_COM_C_READY_STATUS: CommonStatus = 0x2158, unordered;
        /// `QSERDES_V3_COM_CMN_CONFIG`.
        DP_COM_CMN_CONFIG: u32 = 0x215c, unordered;
        /// `QSERDES_V3_COM_SVS_MODE_CLK_SEL`.
        DP_COM_SVS_MODE_CLK_SEL: u32 = 0x2164, unordered;
        /// `QSERDES_V3_TX_CLKBUF_ENABLE` in lane banks A and B.
        DP_TX_CLKBUF_ENABLE: u32 = 0x2208, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_TX_EMP_POST1_LVL` in lane banks A and B.
        DP_TX_TX_EMP_POST1_LVL: u32 = 0x220c, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_TX_DRV_LVL` in lane banks A and B.
        DP_TX_TX_DRV_LVL: u32 = 0x221c, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_RESET_TSYNC_EN` in lane banks A and B.
        DP_TX_RESET_TSYNC_EN: u32 = 0x2224, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_PRE_STALL_LDO_BOOST_EN` in lane banks A and B.
        DP_TX_PRE_STALL_LDO_BOOST_EN: u32 = 0x2228, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_TX_BAND` in lane banks A and B.
        DP_TX_TX_BAND: u32 = 0x222c, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_INTERFACE_SELECT` in lane banks A and B.
        DP_TX_INTERFACE_SELECT: u32 = 0x2234, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_RES_CODE_LANE_OFFSET_TX` in lane banks A and B.
        DP_TX_RES_CODE_LANE_OFFSET_TX: u32 = 0x2244, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_RES_CODE_LANE_OFFSET_RX` in lane banks A and B.
        DP_TX_RES_CODE_LANE_OFFSET_RX: u32 = 0x2248, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_TRANSCEIVER_BIAS_EN` in lane banks A and B.
        DP_TX_TRANSCEIVER_BIAS_EN: u32 = 0x225c, array(2, LANE_STRIDE), unordered;
        /// DP transmitter output control.
        DP_TX_HIGHZ_DRVR_EN: u32 = 0x2260, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_TX_POL_INV` in lane banks A and B.
        DP_TX_TX_POL_INV: u32 = 0x2264, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_PARRATE_REC_DETECT_IDLE_EN` in lane banks A and B.
        DP_TX_PARRATE_REC_DETECT_IDLE_EN: u32 = 0x2268, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_TRAN_DRVR_EMP_EN` in lane banks A and B.
        DP_TX_TRAN_DRVR_EMP_EN: u32 = 0x22c0, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_TX_INTERFACE_MODE` in lane banks A and B.
        DP_TX_TX_INTERFACE_MODE: u32 = 0x22c4, array(2, LANE_STRIDE), unordered;
        /// `QSERDES_V3_TX_VMODE_CTRL1` in lane banks A and B.
        DP_TX_VMODE_CTRL1: u32 = 0x22f0, array(2, LANE_STRIDE), unordered;
        /// DP PHY state control.
        DP_PHY_CFG: u32 = 0x2a10, unordered;
        /// DP PHY power and lane enables.
        DP_PHY_PD_CTL: u32 = 0x2a18, unordered;
        /// DP lane mux.
        DP_PHY_MODE: u32 = 0x2a1c, unordered;
        /// AUX calibration bytes.
        DP_PHY_AUX_CFG0: u32 = 0x2a20, array(10, 4), unordered;
        /// AUX error sources.
        DP_PHY_AUX_INTERRUPT_MASK: u32 = 0x2a48, unordered;
        /// VCO divider.
        DP_PHY_VCO_DIV: u32 = 0x2a64, unordered;
        /// DP lanes zero and one.
        DP_PHY_TX0_TX1_LANE_CTL: u32 = 0x2a6c, unordered;
        /// DP lanes two and three.
        DP_PHY_TX2_TX3_LANE_CTL: u32 = 0x2a88, unordered;
        /// DP PHY readiness.
        DP_PHY_STATUS: DpStatus = 0x2ac0, unordered;
    }
}

hw::regs! {
    /// SM8850 USB PCS, in the same window. The tuning banks have no names
    /// here because their values come from the device tree.
    pub map QMP_V8 {
        /// PCS reset.
        V8_PCS_SW_RESET: u32 = 0x1e00, unordered;
        /// PCS readiness.
        V8_PCS_STATUS: PcsStatus = 0x1e14, unordered;
        /// PCS power.
        V8_PCS_POWER_DOWN_CONTROL: u32 = 0x1e40, unordered;
        /// PCS start.
        V8_PCS_START_CONTROL: u32 = 0x1e44, unordered;
        /// Active-low clamp.
        V8_PCS_MISC_CLAMP_ENABLE: u32 = 0x2000, unordered;
        /// Autonomous wake selection.
        V8_PCS_AUTONOMOUS_MODE_CTRL: u32 = 0x2108, unordered;
        /// Wake latch.
        V8_PCS_LFPS_RXTERM_IRQ_SOURCE_STATUS: u32 = 0x2110, unordered;
        /// Wake acknowledgement.
        V8_PCS_LFPS_RXTERM_IRQ_CLEAR: u32 = 0x2114, unordered;
    }
}

hw::bitfield! {
    /// USB status.
    pub struct PcsStatus(u32) {
        /// Initialization in progress while high.
        PHYSTATUS:[6],
    }
}
hw::bitfield! {
    /// DP SerDes status.
    pub struct CommonStatus(u32) {
        /// PLL state machine completed.
        READY:[0],
    }
}
hw::bitfield! {
    /// DP port status.
    pub struct DpStatus(u32) {
        /// Ready to transmit.
        READY:[1],
    }
}
/// Enable USB 3.
pub const USB3_MODE: u32 = 1;
/// Enable DP.
pub const DP_MODE: u32 = 1 << 1;
/// DP software reset.
pub const SW_DPPHY_RESET: u32 = 1;
/// Select software DP reset.
pub const SW_DPPHY_RESET_MUX: u32 = 1 << 1;
/// USB software reset.
pub const SW_USB3PHY_RESET: u32 = 1 << 2;
/// Select software USB reset.
pub const SW_USB3PHY_RESET_MUX: u32 = 1 << 3;
/// Force software control of the port orientation.
pub const SW_PORTSELECT_MX: u32 = 1 << 1;
/// Detect termination.
pub const ARCVR_DTCT_EN: u32 = 1;
/// Detect low-frequency periodic signalling.
pub const ALFPS_DTCT_EN: u32 = 1 << 1;
/// Detect receiver state change.
pub const ARCVR_DTCT_EVENT_SEL: u32 = 1 << 4;
