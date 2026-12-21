//! IP-level QMP v3 calibration values. Linux `phy-qcom-qmp-combo.c`,
//! `qmp_v3_usb3_*_tbl` and `qmp_v3_dp_*_tbl`. Optional USB programs
//! replace or follow these writes. Lane B uses the same bank at +0x400.
use crate::regs as r;
use hw::{Mmio, Reg};

pub(super) fn apply(mmio: &impl Mmio, program: &[(Reg<u32>, u8)], lane: usize) {
    for &(register, value) in program {
        mmio.write(register.at(lane, r::LANE_STRIDE), u32::from(value));
    }
}

pub(super) const USB3_SERDES: &[(Reg<u32>, u8)] = &[
    (r::COM_PLL_IVCO, 0x07),
    (r::COM_SYSCLK_EN_SEL, 0x14),
    (r::COM_BIAS_EN_CLKBUFLR_EN, 0x08),
    (r::COM_CLK_SELECT, 0x30),
    (r::COM_SYS_CLK_CTRL, 0x02),
    (r::COM_RESETSM_CNTRL2, 0x08),
    (r::COM_CMN_CONFIG, 0x16),
    (r::COM_SVS_MODE_CLK_SEL, 0x01),
    (r::COM_HSCLK_SEL, 0x80),
    (r::COM_DEC_START_MODE0, 0x82),
    (r::COM_DIV_FRAC_START1_MODE0, 0xab),
    (r::COM_DIV_FRAC_START2_MODE0, 0xea),
    (r::COM_DIV_FRAC_START3_MODE0, 0x02),
    (r::COM_CP_CTRL_MODE0, 0x06),
    (r::COM_PLL_RCTRL_MODE0, 0x16),
    (r::COM_PLL_CCTRL_MODE0, 0x36),
    (r::COM_INTEGLOOP_GAIN1_MODE0, 0x00),
    (r::COM_INTEGLOOP_GAIN0_MODE0, 0x3f),
    (r::COM_VCO_TUNE2_MODE0, 0x01),
    (r::COM_VCO_TUNE1_MODE0, 0xc9),
    (r::COM_CORECLK_DIV_MODE0, 0x0a),
    (r::COM_LOCK_CMP3_MODE0, 0x00),
    (r::COM_LOCK_CMP2_MODE0, 0x34),
    (r::COM_LOCK_CMP1_MODE0, 0x15),
    (r::COM_LOCK_CMP_EN, 0x04),
    (r::COM_CORE_CLK_EN, 0x00),
    (r::COM_LOCK_CMP_CFG, 0x00),
    (r::COM_VCO_TUNE_MAP, 0x00),
    (r::COM_SYSCLK_BUF_ENABLE, 0x0a),
    (r::COM_SSC_EN_CENTER, 0x01),
    (r::COM_SSC_PER1, 0x31),
    (r::COM_SSC_PER2, 0x01),
    (r::COM_SSC_ADJ_PER1, 0x00),
    (r::COM_SSC_ADJ_PER2, 0x00),
    (r::COM_SSC_STEP_SIZE1, 0x85),
    (r::COM_SSC_STEP_SIZE2, 0x07),
];

pub(super) const USB3_TX: &[(Reg<u32>, u8)] = &[
    (r::TX_HIGHZ_DRVR_EN, 0x10),
    (r::TX_RCV_DETECT_LVL_2, 0x12),
    (r::TX_LANE_MODE_1, 0x16),
    (r::TX_RES_CODE_LANE_OFFSET_RX, 0x09),
    (r::TX_RES_CODE_LANE_OFFSET_TX, 0x06),
];

pub(super) const DP_SERDES: &[(Reg<u32>, u8)] = &[
    (r::DP_COM_SVS_MODE_CLK_SEL, 0x01),
    (r::DP_COM_SYSCLK_EN_SEL, 0x37),
    (r::DP_COM_SYS_CLK_CTRL, 0x02),
    (r::DP_COM_CLK_ENABLE1, 0x0e),
    (r::DP_COM_SYSCLK_BUF_ENABLE, 0x06),
    (r::DP_COM_CLK_SELECT, 0x30),
    (r::DP_COM_CMN_CONFIG, 0x02),
    (r::DP_COM_DIV_FRAC_START1_MODE0, 0x00),
    (r::DP_COM_INTEGLOOP_GAIN0_MODE0, 0x3f),
    (r::DP_COM_INTEGLOOP_GAIN1_MODE0, 0x00),
    (r::DP_COM_VCO_TUNE_MAP, 0x00),
    (r::DP_COM_LOCK_CMP3_MODE0, 0x00),
    (r::DP_COM_BG_TIMER, 0x0a),
    (r::DP_COM_CORECLK_DIV_MODE0, 0x0a),
    (r::DP_COM_VCO_TUNE_CTRL, 0x00),
    (r::DP_COM_BIAS_EN_CLKBUFLR_EN, 0x3f),
    (r::DP_COM_CORE_CLK_EN, 0x1f),
    (r::DP_COM_PLL_IVCO, 0x07),
    (r::DP_COM_PLL_CCTRL_MODE0, 0x36),
    (r::DP_COM_PLL_RCTRL_MODE0, 0x16),
    (r::DP_COM_CP_CTRL_MODE0, 0x06),
];

pub(super) const DP_SERDES_RBR: &[(Reg<u32>, u8)] = &[
    (r::DP_COM_HSCLK_SEL, 0x0c),
    (r::DP_COM_DEC_START_MODE0, 0x69),
    (r::DP_COM_DIV_FRAC_START2_MODE0, 0x80),
    (r::DP_COM_DIV_FRAC_START3_MODE0, 0x07),
    (r::DP_COM_LOCK_CMP1_MODE0, 0x6f),
    (r::DP_COM_LOCK_CMP2_MODE0, 0x08),
    (r::DP_COM_LOCK_CMP_EN, 0x00),
];

pub(super) const DP_SERDES_HBR: &[(Reg<u32>, u8)] = &[
    (r::DP_COM_HSCLK_SEL, 0x04),
    (r::DP_COM_DEC_START_MODE0, 0x69),
    (r::DP_COM_DIV_FRAC_START2_MODE0, 0x80),
    (r::DP_COM_DIV_FRAC_START3_MODE0, 0x07),
    (r::DP_COM_LOCK_CMP1_MODE0, 0x0f),
    (r::DP_COM_LOCK_CMP2_MODE0, 0x0e),
    (r::DP_COM_LOCK_CMP_EN, 0x00),
];

pub(super) const DP_SERDES_HBR2: &[(Reg<u32>, u8)] = &[
    (r::DP_COM_HSCLK_SEL, 0x00),
    (r::DP_COM_DEC_START_MODE0, 0x8c),
    (r::DP_COM_DIV_FRAC_START2_MODE0, 0x00),
    (r::DP_COM_DIV_FRAC_START3_MODE0, 0x0a),
    (r::DP_COM_LOCK_CMP1_MODE0, 0x1f),
    (r::DP_COM_LOCK_CMP2_MODE0, 0x1c),
    (r::DP_COM_LOCK_CMP_EN, 0x00),
];

pub(super) const DP_SERDES_HBR3: &[(Reg<u32>, u8)] = &[
    (r::DP_COM_HSCLK_SEL, 0x03),
    (r::DP_COM_DEC_START_MODE0, 0x69),
    (r::DP_COM_DIV_FRAC_START2_MODE0, 0x80),
    (r::DP_COM_DIV_FRAC_START3_MODE0, 0x07),
    (r::DP_COM_LOCK_CMP1_MODE0, 0x2f),
    (r::DP_COM_LOCK_CMP2_MODE0, 0x2a),
    (r::DP_COM_LOCK_CMP_EN, 0x08),
];

pub(super) const DP_TX: &[(Reg<u32>, u8)] = &[
    (r::DP_TX_TRANSCEIVER_BIAS_EN, 0x1a),
    (r::DP_TX_VMODE_CTRL1, 0x40),
    (r::DP_TX_PRE_STALL_LDO_BOOST_EN, 0x30),
    (r::DP_TX_INTERFACE_SELECT, 0x3d),
    (r::DP_TX_CLKBUF_ENABLE, 0x0f),
    (r::DP_TX_RESET_TSYNC_EN, 0x03),
    (r::DP_TX_TRAN_DRVR_EMP_EN, 0x03),
    (r::DP_TX_PARRATE_REC_DETECT_IDLE_EN, 0x00),
    (r::DP_TX_TX_INTERFACE_MODE, 0x00),
    (r::DP_TX_TX_BAND, 0x04),
    (r::DP_TX_TX_POL_INV, 0x0a),
    (r::DP_TX_TX_DRV_LVL, 0x38),
    (r::DP_TX_TX_EMP_POST1_LVL, 0x20),
    (r::DP_TX_RES_CODE_LANE_OFFSET_TX, 0x06),
    (r::DP_TX_RES_CODE_LANE_OFFSET_RX, 0x07),
];

pub(super) const USB3_RX: &[(Reg<u32>, u8)] = &[
    (r::RX_UCDR_FASTLOCK_FO_GAIN, 0x0b),
    (r::RX_RX_EQU_ADAPTOR_CNTRL2, 0x0f),
    (r::RX_RX_EQU_ADAPTOR_CNTRL3, 0x4e),
    (r::RX_RX_EQU_ADAPTOR_CNTRL4, 0x18),
    (r::RX_RX_EQ_OFFSET_ADAPTOR_CNTRL1, 0x77),
    (r::RX_RX_OFFSET_ADAPTOR_CNTRL2, 0x80),
    (r::RX_SIGDET_CNTRL, 0x03),
    (r::RX_SIGDET_DEGLITCH_CNTRL, 0x16),
    (r::RX_UCDR_SO_SATURATION_AND_ENABLE, 0x75),
];

pub(super) const USB3_PCS: &[(Reg<u32>, u8)] = &[
    (r::PCS_FLL_CNTRL2, 0x83),
    (r::PCS_FLL_CNT_VAL_L, 0x09),
    (r::PCS_FLL_CNT_VAL_H_TOL, 0xa2),
    (r::PCS_FLL_MAN_CODE, 0x40),
    (r::PCS_FLL_CNTRL1, 0x02),
    (r::PCS_LOCK_DETECT_CONFIG1, 0xd1),
    (r::PCS_LOCK_DETECT_CONFIG2, 0x1f),
    (r::PCS_LOCK_DETECT_CONFIG3, 0x47),
    (r::PCS_POWER_STATE_CONFIG2, 0x1b),
    (r::PCS_RX_SIGDET_LVL, 0xba),
    (r::PCS_TXMGN_V0, 0x9f),
    (r::PCS_TXMGN_V1, 0x9f),
    (r::PCS_TXMGN_V2, 0xb7),
    (r::PCS_TXMGN_V3, 0x4e),
    (r::PCS_TXMGN_V4, 0x65),
    (r::PCS_TXMGN_LS, 0x6b),
    (r::PCS_TXDEEMPH_M6DB_V0, 0x15),
    (r::PCS_TXDEEMPH_M3P5DB_V0, 0x0d),
    (r::PCS_TXDEEMPH_M6DB_V1, 0x15),
    (r::PCS_TXDEEMPH_M3P5DB_V1, 0x0d),
    (r::PCS_TXDEEMPH_M6DB_V2, 0x15),
    (r::PCS_TXDEEMPH_M3P5DB_V2, 0x0d),
    (r::PCS_TXDEEMPH_M6DB_V3, 0x15),
    (r::PCS_TXDEEMPH_M3P5DB_V3, 0x1d),
    (r::PCS_TXDEEMPH_M6DB_V4, 0x15),
    (r::PCS_TXDEEMPH_M3P5DB_V4, 0x0d),
    (r::PCS_TXDEEMPH_M6DB_LS, 0x15),
    (r::PCS_TXDEEMPH_M3P5DB_LS, 0x0d),
    (r::PCS_RATE_SLEW_CNTRL, 0x02),
    (r::PCS_PWRUP_RESET_DLY_TIME_AUXCLK, 0x04),
    (r::PCS_TSYNC_RSYNC_TIME, 0x44),
    (r::PCS_PWRUP_RESET_DLY_TIME_AUXCLK, 0x04),
    (r::PCS_RCVR_DTCT_DLY_P1U2_L, 0xe7),
    (r::PCS_RCVR_DTCT_DLY_P1U2_H, 0x03),
    (r::PCS_RCVR_DTCT_DLY_U3_L, 0x40),
    (r::PCS_RCVR_DTCT_DLY_U3_H, 0x00),
    (r::PCS_RXEQTRAINING_WAIT_TIME, 0x75),
    (r::PCS_LFPS_TX_ECSTART_EQTLOCK, 0x86),
    (r::PCS_RXEQTRAINING_RUN_TIME, 0x13),
];
