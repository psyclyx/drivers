// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/gcc-canoe.c, vdd-level.h and
// include/dt-bindings/clock/qcom,gcc-canoe.h.
// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
//! Canoe global clock controller.
use super::{Poke, Profile, clock, divider, gate, pll, post, root, selector, vote};
use crate::tree::{
    Descriptor, Frequency, Halt, Input, Kind, Layout, Limits, Mode, Mux, Rail, Source,
};
/// aggre noc pcie axi clk.
pub const GCC_AGGRE_NOC_PCIE_AXI_CLK: u16 = 0;
/// aggre ufs phy axi clk.
pub const GCC_AGGRE_UFS_PHY_AXI_CLK: u16 = 1;
/// aggre ufs phy axi hw ctl clk.
pub const GCC_AGGRE_UFS_PHY_AXI_HW_CTL_CLK: u16 = 2;
/// aggre usb3 prim axi clk.
pub const GCC_AGGRE_USB3_PRIM_AXI_CLK: u16 = 3;
/// boot rom ahb clk.
pub const GCC_BOOT_ROM_AHB_CLK: u16 = 4;
/// cam bist mclk ahb clk (always on or unassigned).
pub const GCC_CAM_BIST_MCLK_AHB_CLK: u16 = 5;
/// camera ahb clk (always on or unassigned).
pub const GCC_CAMERA_AHB_CLK: u16 = 6;
/// camera hf axi clk.
pub const GCC_CAMERA_HF_AXI_CLK: u16 = 7;
/// camera sf axi clk.
pub const GCC_CAMERA_SF_AXI_CLK: u16 = 8;
/// camera xo clk (always on or unassigned).
pub const GCC_CAMERA_XO_CLK: u16 = 9;
/// cfg noc pcie anoc ahb clk.
pub const GCC_CFG_NOC_PCIE_ANOC_AHB_CLK: u16 = 10;
/// cfg noc usb3 prim axi clk.
pub const GCC_CFG_NOC_USB3_PRIM_AXI_CLK: u16 = 11;
/// cnoc pcie sf axi clk.
pub const GCC_CNOC_PCIE_SF_AXI_CLK: u16 = 12;
/// ddrss pcie sf qtb clk.
pub const GCC_DDRSS_PCIE_SF_QTB_CLK: u16 = 13;
/// disp ahb clk (always on or unassigned).
pub const GCC_DISP_AHB_CLK: u16 = 14;
/// disp hf axi clk.
pub const GCC_DISP_HF_AXI_CLK: u16 = 15;
/// disp sf axi clk.
pub const GCC_DISP_SF_AXI_CLK: u16 = 16;
/// eva ahb clk (always on or unassigned).
pub const GCC_EVA_AHB_CLK: u16 = 17;
/// eva axi0 clk.
pub const GCC_EVA_AXI0_CLK: u16 = 18;
/// eva axi0c clk.
pub const GCC_EVA_AXI0C_CLK: u16 = 19;
/// eva xo clk (always on or unassigned).
pub const GCC_EVA_XO_CLK: u16 = 20;
/// gp1 clk.
pub const GCC_GP1_CLK: u16 = 21;
/// gp1 clk src.
pub const GCC_GP1_CLK_SRC: u16 = 22;
/// gp2 clk.
pub const GCC_GP2_CLK: u16 = 23;
/// gp2 clk src.
pub const GCC_GP2_CLK_SRC: u16 = 24;
/// gp3 clk.
pub const GCC_GP3_CLK: u16 = 25;
/// gp3 clk src.
pub const GCC_GP3_CLK_SRC: u16 = 26;
/// gpll0.
pub const GCC_GPLL0: u16 = 27;
/// gpll0 out even.
pub const GCC_GPLL0_OUT_EVEN: u16 = 28;
/// gpll1.
pub const GCC_GPLL1: u16 = 29;
/// gpll4.
pub const GCC_GPLL4: u16 = 30;
/// gpll7.
pub const GCC_GPLL7: u16 = 31;
/// gpll9.
pub const GCC_GPLL9: u16 = 32;
/// gpu cfg ahb clk (always on or unassigned).
pub const GCC_GPU_CFG_AHB_CLK: u16 = 33;
/// gpu gemnoc gfx clk.
pub const GCC_GPU_GEMNOC_GFX_CLK: u16 = 34;
/// gpu gpll0 clk src.
pub const GCC_GPU_GPLL0_CLK_SRC: u16 = 35;
/// gpu gpll0 div clk src.
pub const GCC_GPU_GPLL0_DIV_CLK_SRC: u16 = 36;
/// pcie 0 aux clk.
pub const GCC_PCIE_0_AUX_CLK: u16 = 37;
/// pcie 0 aux clk src.
pub const GCC_PCIE_0_AUX_CLK_SRC: u16 = 38;
/// pcie 0 cfg ahb clk.
pub const GCC_PCIE_0_CFG_AHB_CLK: u16 = 39;
/// pcie 0 mstr axi clk.
pub const GCC_PCIE_0_MSTR_AXI_CLK: u16 = 40;
/// pcie 0 phy aux clk.
pub const GCC_PCIE_0_PHY_AUX_CLK: u16 = 41;
/// pcie 0 phy aux clk src.
pub const GCC_PCIE_0_PHY_AUX_CLK_SRC: u16 = 42;
/// pcie 0 phy rchng clk.
pub const GCC_PCIE_0_PHY_RCHNG_CLK: u16 = 43;
/// pcie 0 phy rchng clk src.
pub const GCC_PCIE_0_PHY_RCHNG_CLK_SRC: u16 = 44;
/// pcie 0 pipe clk.
pub const GCC_PCIE_0_PIPE_CLK: u16 = 45;
/// pcie 0 pipe clk src.
pub const GCC_PCIE_0_PIPE_CLK_SRC: u16 = 46;
/// pcie 0 slv axi clk.
pub const GCC_PCIE_0_SLV_AXI_CLK: u16 = 47;
/// pcie 0 slv q2a axi clk.
pub const GCC_PCIE_0_SLV_Q2A_AXI_CLK: u16 = 48;
/// pcie rscc cfg ahb clk (always on or unassigned).
pub const GCC_PCIE_RSCC_CFG_AHB_CLK: u16 = 49;
/// pcie rscc xo clk (always on or unassigned).
pub const GCC_PCIE_RSCC_XO_CLK: u16 = 50;
/// pdm2 clk.
pub const GCC_PDM2_CLK: u16 = 51;
/// pdm2 clk src.
pub const GCC_PDM2_CLK_SRC: u16 = 52;
/// pdm ahb clk.
pub const GCC_PDM_AHB_CLK: u16 = 53;
/// pdm xo4 clk.
pub const GCC_PDM_XO4_CLK: u16 = 54;
/// qmip camera cmd ahb clk (always on or unassigned).
pub const GCC_QMIP_CAMERA_CMD_AHB_CLK: u16 = 55;
/// qmip camera nrt ahb clk (always on or unassigned).
pub const GCC_QMIP_CAMERA_NRT_AHB_CLK: u16 = 56;
/// qmip camera rt ahb clk (always on or unassigned).
pub const GCC_QMIP_CAMERA_RT_AHB_CLK: u16 = 57;
/// qmip disp dcp sf ahb clk (always on or unassigned).
pub const GCC_QMIP_DISP_DCP_SF_AHB_CLK: u16 = 58;
/// qmip gpu ahb clk (always on or unassigned).
pub const GCC_QMIP_GPU_AHB_CLK: u16 = 59;
/// qmip pcie ahb clk (always on or unassigned).
pub const GCC_QMIP_PCIE_AHB_CLK: u16 = 60;
/// qmip video cv cpu ahb clk (always on or unassigned).
pub const GCC_QMIP_VIDEO_CV_CPU_AHB_CLK: u16 = 61;
/// qmip video cvp ahb clk (always on or unassigned).
pub const GCC_QMIP_VIDEO_CVP_AHB_CLK: u16 = 62;
/// qmip video v cpu ahb clk (always on or unassigned).
pub const GCC_QMIP_VIDEO_V_CPU_AHB_CLK: u16 = 63;
/// qmip video vcodec ahb clk (always on or unassigned).
pub const GCC_QMIP_VIDEO_VCODEC_AHB_CLK: u16 = 64;
/// qupv3 i2c core clk.
pub const GCC_QUPV3_I2C_CORE_CLK: u16 = 65;
/// qupv3 i2c s0 clk.
pub const GCC_QUPV3_I2C_S0_CLK: u16 = 66;
/// qupv3 i2c s0 clk src.
pub const GCC_QUPV3_I2C_S0_CLK_SRC: u16 = 67;
/// qupv3 i2c s1 clk.
pub const GCC_QUPV3_I2C_S1_CLK: u16 = 68;
/// qupv3 i2c s1 clk src.
pub const GCC_QUPV3_I2C_S1_CLK_SRC: u16 = 69;
/// qupv3 i2c s2 clk.
pub const GCC_QUPV3_I2C_S2_CLK: u16 = 70;
/// qupv3 i2c s2 clk src.
pub const GCC_QUPV3_I2C_S2_CLK_SRC: u16 = 71;
/// qupv3 i2c s3 clk.
pub const GCC_QUPV3_I2C_S3_CLK: u16 = 72;
/// qupv3 i2c s3 clk src.
pub const GCC_QUPV3_I2C_S3_CLK_SRC: u16 = 73;
/// qupv3 i2c s4 clk.
pub const GCC_QUPV3_I2C_S4_CLK: u16 = 74;
/// qupv3 i2c s4 clk src.
pub const GCC_QUPV3_I2C_S4_CLK_SRC: u16 = 75;
/// qupv3 i2c s ahb clk.
pub const GCC_QUPV3_I2C_S_AHB_CLK: u16 = 76;
/// qupv3 wrap1 core 2x clk.
pub const GCC_QUPV3_WRAP1_CORE_2X_CLK: u16 = 77;
/// qupv3 wrap1 core clk.
pub const GCC_QUPV3_WRAP1_CORE_CLK: u16 = 78;
/// qupv3 wrap1 qspi ref clk.
pub const GCC_QUPV3_WRAP1_QSPI_REF_CLK: u16 = 79;
/// qupv3 wrap1 qspi ref clk src.
pub const GCC_QUPV3_WRAP1_QSPI_REF_CLK_SRC: u16 = 80;
/// qupv3 wrap1 s0 clk.
pub const GCC_QUPV3_WRAP1_S0_CLK: u16 = 81;
/// qupv3 wrap1 s0 clk src.
pub const GCC_QUPV3_WRAP1_S0_CLK_SRC: u16 = 82;
/// qupv3 wrap1 s1 clk.
pub const GCC_QUPV3_WRAP1_S1_CLK: u16 = 83;
/// qupv3 wrap1 s1 clk src.
pub const GCC_QUPV3_WRAP1_S1_CLK_SRC: u16 = 84;
/// qupv3 wrap1 s2 clk.
pub const GCC_QUPV3_WRAP1_S2_CLK: u16 = 85;
/// qupv3 wrap1 s2 clk src.
pub const GCC_QUPV3_WRAP1_S2_CLK_SRC: u16 = 86;
/// qupv3 wrap1 s3 clk.
pub const GCC_QUPV3_WRAP1_S3_CLK: u16 = 87;
/// qupv3 wrap1 s3 clk src.
pub const GCC_QUPV3_WRAP1_S3_CLK_SRC: u16 = 88;
/// qupv3 wrap1 s4 clk.
pub const GCC_QUPV3_WRAP1_S4_CLK: u16 = 89;
/// qupv3 wrap1 s4 clk src.
pub const GCC_QUPV3_WRAP1_S4_CLK_SRC: u16 = 90;
/// qupv3 wrap1 s5 clk.
pub const GCC_QUPV3_WRAP1_S5_CLK: u16 = 91;
/// qupv3 wrap1 s5 clk src.
pub const GCC_QUPV3_WRAP1_S5_CLK_SRC: u16 = 92;
/// qupv3 wrap1 s6 clk.
pub const GCC_QUPV3_WRAP1_S6_CLK: u16 = 93;
/// qupv3 wrap1 s6 clk src.
pub const GCC_QUPV3_WRAP1_S6_CLK_SRC: u16 = 94;
/// qupv3 wrap1 s7 clk.
pub const GCC_QUPV3_WRAP1_S7_CLK: u16 = 95;
/// qupv3 wrap1 s7 clk src.
pub const GCC_QUPV3_WRAP1_S7_CLK_SRC: u16 = 96;
/// qupv3 wrap2 core 2x clk.
pub const GCC_QUPV3_WRAP2_CORE_2X_CLK: u16 = 97;
/// qupv3 wrap2 core clk.
pub const GCC_QUPV3_WRAP2_CORE_CLK: u16 = 98;
/// qupv3 wrap2 s0 clk.
pub const GCC_QUPV3_WRAP2_S0_CLK: u16 = 99;
/// qupv3 wrap2 s0 clk src.
pub const GCC_QUPV3_WRAP2_S0_CLK_SRC: u16 = 100;
/// qupv3 wrap2 s1 clk.
pub const GCC_QUPV3_WRAP2_S1_CLK: u16 = 101;
/// qupv3 wrap2 s1 clk src.
pub const GCC_QUPV3_WRAP2_S1_CLK_SRC: u16 = 102;
/// qupv3 wrap2 s2 clk.
pub const GCC_QUPV3_WRAP2_S2_CLK: u16 = 103;
/// qupv3 wrap2 s2 clk src.
pub const GCC_QUPV3_WRAP2_S2_CLK_SRC: u16 = 104;
/// qupv3 wrap2 s3 clk.
pub const GCC_QUPV3_WRAP2_S3_CLK: u16 = 105;
/// qupv3 wrap2 s3 clk src.
pub const GCC_QUPV3_WRAP2_S3_CLK_SRC: u16 = 106;
/// qupv3 wrap2 s4 clk.
pub const GCC_QUPV3_WRAP2_S4_CLK: u16 = 107;
/// qupv3 wrap2 s4 clk src.
pub const GCC_QUPV3_WRAP2_S4_CLK_SRC: u16 = 108;
/// qupv3 wrap3 core 2x clk.
pub const GCC_QUPV3_WRAP3_CORE_2X_CLK: u16 = 109;
/// qupv3 wrap3 core clk.
pub const GCC_QUPV3_WRAP3_CORE_CLK: u16 = 110;
/// qupv3 wrap3 ibi ctrl 0 clk src.
pub const GCC_QUPV3_WRAP3_IBI_CTRL_0_CLK_SRC: u16 = 111;
/// qupv3 wrap3 ibi ctrl 1 clk.
pub const GCC_QUPV3_WRAP3_IBI_CTRL_1_CLK: u16 = 112;
/// qupv3 wrap3 ibi ctrl 2 clk.
pub const GCC_QUPV3_WRAP3_IBI_CTRL_2_CLK: u16 = 113;
/// qupv3 wrap3 s0 clk.
pub const GCC_QUPV3_WRAP3_S0_CLK: u16 = 114;
/// qupv3 wrap3 s0 clk src.
pub const GCC_QUPV3_WRAP3_S0_CLK_SRC: u16 = 115;
/// qupv3 wrap3 s1 clk.
pub const GCC_QUPV3_WRAP3_S1_CLK: u16 = 116;
/// qupv3 wrap3 s1 clk src.
pub const GCC_QUPV3_WRAP3_S1_CLK_SRC: u16 = 117;
/// qupv3 wrap3 s2 clk.
pub const GCC_QUPV3_WRAP3_S2_CLK: u16 = 118;
/// qupv3 wrap3 s2 clk src.
pub const GCC_QUPV3_WRAP3_S2_CLK_SRC: u16 = 119;
/// qupv3 wrap3 s3 clk.
pub const GCC_QUPV3_WRAP3_S3_CLK: u16 = 120;
/// qupv3 wrap3 s3 clk src.
pub const GCC_QUPV3_WRAP3_S3_CLK_SRC: u16 = 121;
/// qupv3 wrap3 s4 clk.
pub const GCC_QUPV3_WRAP3_S4_CLK: u16 = 122;
/// qupv3 wrap3 s4 clk src.
pub const GCC_QUPV3_WRAP3_S4_CLK_SRC: u16 = 123;
/// qupv3 wrap3 s5 clk.
pub const GCC_QUPV3_WRAP3_S5_CLK: u16 = 124;
/// qupv3 wrap3 s5 clk src.
pub const GCC_QUPV3_WRAP3_S5_CLK_SRC: u16 = 125;
/// qupv3 wrap4 core 2x clk.
pub const GCC_QUPV3_WRAP4_CORE_2X_CLK: u16 = 126;
/// qupv3 wrap4 core clk.
pub const GCC_QUPV3_WRAP4_CORE_CLK: u16 = 127;
/// qupv3 wrap4 s0 clk.
pub const GCC_QUPV3_WRAP4_S0_CLK: u16 = 128;
/// qupv3 wrap4 s0 clk src.
pub const GCC_QUPV3_WRAP4_S0_CLK_SRC: u16 = 129;
/// qupv3 wrap4 s1 clk.
pub const GCC_QUPV3_WRAP4_S1_CLK: u16 = 130;
/// qupv3 wrap4 s1 clk src.
pub const GCC_QUPV3_WRAP4_S1_CLK_SRC: u16 = 131;
/// qupv3 wrap4 s2 clk.
pub const GCC_QUPV3_WRAP4_S2_CLK: u16 = 132;
/// qupv3 wrap4 s2 clk src.
pub const GCC_QUPV3_WRAP4_S2_CLK_SRC: u16 = 133;
/// qupv3 wrap4 s3 clk.
pub const GCC_QUPV3_WRAP4_S3_CLK: u16 = 134;
/// qupv3 wrap4 s3 clk src.
pub const GCC_QUPV3_WRAP4_S3_CLK_SRC: u16 = 135;
/// qupv3 wrap4 s4 clk.
pub const GCC_QUPV3_WRAP4_S4_CLK: u16 = 136;
/// qupv3 wrap4 s4 clk src.
pub const GCC_QUPV3_WRAP4_S4_CLK_SRC: u16 = 137;
/// qupv3 wrap 1 m axi clk.
pub const GCC_QUPV3_WRAP_1_M_AXI_CLK: u16 = 138;
/// qupv3 wrap 1 s ahb clk.
pub const GCC_QUPV3_WRAP_1_S_AHB_CLK: u16 = 139;
/// qupv3 wrap 2 m ahb clk.
pub const GCC_QUPV3_WRAP_2_M_AHB_CLK: u16 = 140;
/// qupv3 wrap 2 s ahb clk.
pub const GCC_QUPV3_WRAP_2_S_AHB_CLK: u16 = 141;
/// qupv3 wrap 3 ibi 1 ahb clk.
pub const GCC_QUPV3_WRAP_3_IBI_1_AHB_CLK: u16 = 142;
/// qupv3 wrap 3 ibi 2 ahb clk.
pub const GCC_QUPV3_WRAP_3_IBI_2_AHB_CLK: u16 = 143;
/// qupv3 wrap 3 m ahb clk.
pub const GCC_QUPV3_WRAP_3_M_AHB_CLK: u16 = 144;
/// qupv3 wrap 3 s ahb clk.
pub const GCC_QUPV3_WRAP_3_S_AHB_CLK: u16 = 145;
/// qupv3 wrap 4 m ahb clk.
pub const GCC_QUPV3_WRAP_4_M_AHB_CLK: u16 = 146;
/// qupv3 wrap 4 s ahb clk.
pub const GCC_QUPV3_WRAP_4_S_AHB_CLK: u16 = 147;
/// sdcc2 ahb clk.
pub const GCC_SDCC2_AHB_CLK: u16 = 148;
/// sdcc2 apps clk.
pub const GCC_SDCC2_APPS_CLK: u16 = 149;
/// sdcc2 apps clk src.
pub const GCC_SDCC2_APPS_CLK_SRC: u16 = 150;
/// sdcc4 ahb clk.
pub const GCC_SDCC4_AHB_CLK: u16 = 151;
/// sdcc4 apps clk.
pub const GCC_SDCC4_APPS_CLK: u16 = 152;
/// sdcc4 apps clk src.
pub const GCC_SDCC4_APPS_CLK_SRC: u16 = 153;
/// ufs phy ahb clk.
pub const GCC_UFS_PHY_AHB_CLK: u16 = 154;
/// ufs phy axi clk.
pub const GCC_UFS_PHY_AXI_CLK: u16 = 155;
/// ufs phy axi clk src.
pub const GCC_UFS_PHY_AXI_CLK_SRC: u16 = 156;
/// ufs phy axi hw ctl clk.
pub const GCC_UFS_PHY_AXI_HW_CTL_CLK: u16 = 157;
/// ufs phy ice core clk.
pub const GCC_UFS_PHY_ICE_CORE_CLK: u16 = 158;
/// ufs phy ice core clk src.
pub const GCC_UFS_PHY_ICE_CORE_CLK_SRC: u16 = 159;
/// ufs phy ice core hw ctl clk.
pub const GCC_UFS_PHY_ICE_CORE_HW_CTL_CLK: u16 = 160;
/// ufs phy phy aux clk.
pub const GCC_UFS_PHY_PHY_AUX_CLK: u16 = 161;
/// ufs phy phy aux clk src.
pub const GCC_UFS_PHY_PHY_AUX_CLK_SRC: u16 = 162;
/// ufs phy phy aux hw ctl clk.
pub const GCC_UFS_PHY_PHY_AUX_HW_CTL_CLK: u16 = 163;
/// ufs phy rx symbol 0 clk.
pub const GCC_UFS_PHY_RX_SYMBOL_0_CLK: u16 = 164;
/// ufs phy rx symbol 0 clk src.
pub const GCC_UFS_PHY_RX_SYMBOL_0_CLK_SRC: u16 = 165;
/// ufs phy rx symbol 1 clk.
pub const GCC_UFS_PHY_RX_SYMBOL_1_CLK: u16 = 166;
/// ufs phy rx symbol 1 clk src.
pub const GCC_UFS_PHY_RX_SYMBOL_1_CLK_SRC: u16 = 167;
/// ufs phy tx symbol 0 clk.
pub const GCC_UFS_PHY_TX_SYMBOL_0_CLK: u16 = 168;
/// ufs phy tx symbol 0 clk src.
pub const GCC_UFS_PHY_TX_SYMBOL_0_CLK_SRC: u16 = 169;
/// ufs phy unipro core clk.
pub const GCC_UFS_PHY_UNIPRO_CORE_CLK: u16 = 170;
/// ufs phy unipro core clk src.
pub const GCC_UFS_PHY_UNIPRO_CORE_CLK_SRC: u16 = 171;
/// ufs phy unipro core hw ctl clk.
pub const GCC_UFS_PHY_UNIPRO_CORE_HW_CTL_CLK: u16 = 172;
/// usb30 prim master clk.
pub const GCC_USB30_PRIM_MASTER_CLK: u16 = 173;
/// usb30 prim master clk src.
pub const GCC_USB30_PRIM_MASTER_CLK_SRC: u16 = 174;
/// usb30 prim mock utmi clk.
pub const GCC_USB30_PRIM_MOCK_UTMI_CLK: u16 = 175;
/// usb30 prim mock utmi clk src.
pub const GCC_USB30_PRIM_MOCK_UTMI_CLK_SRC: u16 = 176;
/// usb30 prim mock utmi postdiv clk src.
pub const GCC_USB30_PRIM_MOCK_UTMI_POSTDIV_CLK_SRC: u16 = 177;
/// usb30 prim sleep clk.
pub const GCC_USB30_PRIM_SLEEP_CLK: u16 = 178;
/// usb3 prim phy aux clk.
pub const GCC_USB3_PRIM_PHY_AUX_CLK: u16 = 179;
/// usb3 prim phy aux clk src.
pub const GCC_USB3_PRIM_PHY_AUX_CLK_SRC: u16 = 180;
/// usb3 prim phy com aux clk.
pub const GCC_USB3_PRIM_PHY_COM_AUX_CLK: u16 = 181;
/// usb3 prim phy pipe clk.
pub const GCC_USB3_PRIM_PHY_PIPE_CLK: u16 = 182;
/// usb3 prim phy pipe clk src.
pub const GCC_USB3_PRIM_PHY_PIPE_CLK_SRC: u16 = 183;
/// video ahb clk (always on or unassigned).
pub const GCC_VIDEO_AHB_CLK: u16 = 184;
/// video axi0 clk.
pub const GCC_VIDEO_AXI0_CLK: u16 = 185;
/// video axi1 clk.
pub const GCC_VIDEO_AXI1_CLK: u16 = 186;
/// video xo clk (always on or unassigned).
pub const GCC_VIDEO_XO_CLK: u16 = 187;
const VDD_0: Limits = Limits::new(
    Rail::Cx,
    &[(50_000_000, 56), (100_000_000, 128), (200_000_000, 256)],
);
const VDD_1: Limits = Limits::new(
    Rail::Cx,
    &[
        (621_000_000, 52),
        (1_066_000_000, 128),
        (1_600_000_000, 192),
        (2_000_000_000, 256),
        (2_500_000_000, 384),
    ],
);
const VDD_2: Limits = Limits::new(Rail::Cx, &[(19_200_000, 56)]).with(&[Rail::Mx]);
const VDD_3: Limits = Limits::new(Rail::Cx, &[(100_000_000, 56)]);
const VDD_4: Limits = Limits::new(Rail::Cx, &[(60_000_000, 56)]);
const VDD_5: Limits = Limits::new(Rail::Cx, &[(19_200_000, 56)]);
const VDD_6: Limits = Limits::new(
    Rail::Cx,
    &[(120_000_000, 56), (150_000_000, 64), (250_000_000, 128)],
)
.with(&[Rail::Mx]);
const VDD_7: Limits = Limits::new(
    Rail::Cx,
    &[(60_000_000, 56), (75_000_000, 64), (100_000_000, 128)],
)
.with(&[Rail::Mx]);
const VDD_8: Limits = Limits::new(
    Rail::Cx,
    &[(60_000_000, 56), (75_000_000, 64), (120_000_000, 128)],
)
.with(&[Rail::Mx]);
const VDD_9: Limits = Limits::new(Rail::Cx, &[(37_500_000, 56)]).with(&[Rail::Mx]);
const VDD_10: Limits = Limits::new(
    Rail::Cx,
    &[(60_000_000, 56), (75_000_000, 64), (128_000_000, 128)],
)
.with(&[Rail::Mx]);
const VDD_11: Limits = Limits::new(
    Rail::Cx,
    &[(75_000_000, 56), (100_000_000, 64), (202_000_000, 192)],
)
.with(&[Rail::Mx]);
const VDD_12: Limits = Limits::new(Rail::Cx, &[(75_000_000, 56)]).with(&[Rail::Mx]);
const VDD_13: Limits = Limits::new(
    Rail::Cx,
    &[
        (75_000_000, 56),
        (100_000_000, 64),
        (201_500_000, 128),
        (403_000_000, 256),
    ],
)
.with(&[Rail::Mx]);
const VDD_14: Limits = Limits::new(
    Rail::Cx,
    &[
        (66_666_667, 56),
        (133_333_333, 128),
        (200_000_000, 256),
        (240_000_000, 384),
    ],
)
.with(&[Rail::Mx]);
const MUX_0: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GCC_GPLL0)),
    Mux(5, Source::Input(Input::Sleep)),
    Mux(6, Source::Local(GCC_GPLL0_OUT_EVEN)),
];
const MUX_1: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(5, Source::Input(Input::Sleep)),
];
const MUX_2: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GCC_GPLL0)),
    Mux(6, Source::Local(GCC_GPLL0_OUT_EVEN)),
];
const MUX_3: &[Mux] = &[
    Mux(0, Source::Input(Input::PciePipe)),
    Mux(2, Source::Input(Input::Xo)),
];
const MUX_4: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GCC_GPLL0)),
    Mux(2, Source::Local(GCC_GPLL7)),
    Mux(6, Source::Local(GCC_GPLL0_OUT_EVEN)),
];
const MUX_5: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GCC_GPLL0)),
    Mux(4, Source::Local(GCC_GPLL1)),
    Mux(5, Source::Local(GCC_GPLL4)),
    Mux(6, Source::Local(GCC_GPLL0_OUT_EVEN)),
];
const MUX_6: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GCC_GPLL0)),
    Mux(2, Source::Local(GCC_GPLL9)),
    Mux(5, Source::Local(GCC_GPLL4)),
    Mux(6, Source::Local(GCC_GPLL0_OUT_EVEN)),
];
const MUX_7: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GCC_GPLL0)),
    Mux(5, Source::Local(GCC_GPLL4)),
    Mux(6, Source::Local(GCC_GPLL0_OUT_EVEN)),
];
const MUX_8: &[Mux] = &[Mux(0, Source::Input(Input::Xo))];
const MUX_9: &[Mux] = &[
    Mux(0, Source::Input(Input::UfsRx0)),
    Mux(2, Source::Input(Input::Xo)),
];
const MUX_10: &[Mux] = &[
    Mux(0, Source::Input(Input::UfsRx1)),
    Mux(2, Source::Input(Input::Xo)),
];
const MUX_11: &[Mux] = &[
    Mux(0, Source::Input(Input::UfsTx0)),
    Mux(2, Source::Input(Input::Xo)),
];
const MUX_12: &[Mux] = &[
    Mux(0, Source::Input(Input::UsbPipe)),
    Mux(2, Source::Input(Input::Xo)),
];
const RATES_0: &[Frequency] = &[
    Frequency::new(50_000_000, 6, 11, 0, 0),
    Frequency::new(100_000_000, 1, 11, 0, 0),
    Frequency::new(200_000_000, 1, 5, 0, 0),
];
const RATES_1: &[Frequency] = &[Frequency::new(19_200_000, 0, 1, 0, 0)];
const RATES_2: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(100_000_000, 6, 5, 0, 0),
];
const RATES_3: &[Frequency] = &[Frequency::new(60_000_000, 1, 19, 0, 0)];
const RATES_4: &[Frequency] = &[
    Frequency::new(7_372_800, 6, 1, 384, 15625),
    Frequency::new(14_745_600, 6, 1, 768, 15625),
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(29_491_200, 6, 1, 1536, 15625),
    Frequency::new(32_000_000, 6, 1, 8, 75),
    Frequency::new(48_000_000, 6, 1, 4, 25),
    Frequency::new(51_200_000, 6, 1, 64, 375),
    Frequency::new(64_000_000, 6, 1, 16, 75),
    Frequency::new(66_666_667, 1, 17, 0, 0),
    Frequency::new(75_000_000, 6, 7, 0, 0),
    Frequency::new(80_000_000, 6, 1, 4, 15),
    Frequency::new(96_000_000, 6, 1, 8, 25),
    Frequency::new(100_000_000, 1, 11, 0, 0),
    Frequency::new(102_400_000, 6, 1, 128, 375),
    Frequency::new(112_000_000, 6, 1, 28, 75),
    Frequency::new(117_964_800, 6, 1, 6144, 15625),
    Frequency::new(120_000_000, 1, 9, 0, 0),
    Frequency::new(150_000_000, 6, 3, 0, 0),
    Frequency::new(250_000_000, 2, 3, 0, 0),
];
const RATES_5: &[Frequency] = &[
    Frequency::new(7_372_800, 6, 1, 384, 15625),
    Frequency::new(14_745_600, 6, 1, 768, 15625),
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(29_491_200, 6, 1, 1536, 15625),
    Frequency::new(32_000_000, 6, 1, 8, 75),
    Frequency::new(48_000_000, 6, 1, 4, 25),
    Frequency::new(51_200_000, 6, 1, 64, 375),
    Frequency::new(60_000_000, 6, 9, 0, 0),
    Frequency::new(64_000_000, 6, 1, 16, 75),
    Frequency::new(66_666_667, 1, 17, 0, 0),
    Frequency::new(75_000_000, 6, 7, 0, 0),
    Frequency::new(80_000_000, 6, 1, 4, 15),
    Frequency::new(96_000_000, 6, 1, 8, 25),
    Frequency::new(100_000_000, 1, 11, 0, 0),
];
const RATES_6: &[Frequency] = &[
    Frequency::new(7_372_800, 6, 1, 384, 15625),
    Frequency::new(14_745_600, 6, 1, 768, 15625),
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(29_491_200, 6, 1, 1536, 15625),
    Frequency::new(32_000_000, 6, 1, 8, 75),
    Frequency::new(48_000_000, 6, 1, 4, 25),
    Frequency::new(51_200_000, 6, 1, 64, 375),
    Frequency::new(60_000_000, 6, 9, 0, 0),
    Frequency::new(64_000_000, 6, 1, 16, 75),
    Frequency::new(66_666_667, 1, 17, 0, 0),
    Frequency::new(75_000_000, 6, 7, 0, 0),
    Frequency::new(80_000_000, 6, 1, 4, 15),
    Frequency::new(96_000_000, 6, 1, 8, 25),
    Frequency::new(100_000_000, 1, 11, 0, 0),
    Frequency::new(102_400_000, 6, 1, 128, 375),
    Frequency::new(112_000_000, 6, 1, 28, 75),
    Frequency::new(117_964_800, 6, 1, 6144, 15625),
    Frequency::new(120_000_000, 1, 9, 0, 0),
];
const RATES_7: &[Frequency] = &[Frequency::new(37_500_000, 6, 15, 0, 0)];
const RATES_8: &[Frequency] = &[
    Frequency::new(7_372_800, 6, 1, 384, 15625),
    Frequency::new(14_745_600, 6, 1, 768, 15625),
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(29_491_200, 6, 1, 1536, 15625),
    Frequency::new(32_000_000, 6, 1, 8, 75),
    Frequency::new(48_000_000, 6, 1, 4, 25),
    Frequency::new(51_200_000, 6, 1, 64, 375),
    Frequency::new(60_000_000, 6, 9, 0, 0),
    Frequency::new(64_000_000, 6, 1, 16, 75),
    Frequency::new(66_666_667, 1, 17, 0, 0),
    Frequency::new(75_000_000, 6, 7, 0, 0),
    Frequency::new(80_000_000, 6, 1, 4, 15),
    Frequency::new(96_000_000, 6, 1, 8, 25),
    Frequency::new(100_000_000, 1, 11, 0, 0),
    Frequency::new(102_400_000, 6, 1, 128, 375),
    Frequency::new(112_000_000, 6, 1, 28, 75),
    Frequency::new(117_964_800, 6, 1, 6144, 15625),
    Frequency::new(120_000_000, 1, 9, 0, 0),
    Frequency::new(128_000_000, 1, 1, 16, 75),
];
const RATES_9: &[Frequency] = &[
    Frequency::new(400_000, 0, 23, 1, 4),
    Frequency::new(25_000_000, 6, 23, 0, 0),
    Frequency::new(37_500_000, 6, 15, 0, 0),
    Frequency::new(50_000_000, 6, 11, 0, 0),
    Frequency::new(75_000_000, 6, 7, 0, 0),
    Frequency::new(100_000_000, 6, 5, 0, 0),
    Frequency::new(202_000_000, 2, 7, 0, 0),
];
const RATES_10: &[Frequency] = &[
    Frequency::new(400_000, 0, 23, 1, 4),
    Frequency::new(25_000_000, 6, 23, 0, 0),
    Frequency::new(75_000_000, 6, 7, 0, 0),
];
const RATES_11: &[Frequency] = &[
    Frequency::new(25_000_000, 6, 23, 0, 0),
    Frequency::new(75_000_000, 6, 7, 0, 0),
    Frequency::new(100_000_000, 6, 5, 0, 0),
    Frequency::new(201_500_000, 5, 7, 0, 0),
    Frequency::new(403_000_000, 5, 3, 0, 0),
];
const RATES_12: &[Frequency] = &[
    Frequency::new(75_000_000, 6, 7, 0, 0),
    Frequency::new(100_000_000, 6, 5, 0, 0),
    Frequency::new(201_500_000, 5, 7, 0, 0),
    Frequency::new(403_000_000, 5, 3, 0, 0),
];
const RATES_13: &[Frequency] = &[
    Frequency::new(9_600_000, 0, 3, 0, 0),
    Frequency::new(19_200_000, 0, 1, 0, 0),
];
const RATES_14: &[Frequency] = &[
    Frequency::new(66_666_667, 6, 8, 0, 0),
    Frequency::new(133_333_333, 1, 8, 0, 0),
    Frequency::new(200_000_000, 1, 5, 0, 0),
    Frequency::new(240_000_000, 1, 4, 0, 0),
];
/// Descriptors indexed by hardware binding.
pub static CLOCKS: [Descriptor; 188] = [
    clock!(
        GCC_AGGRE_NOC_PCIE_AXI_CLK,
        Limits::NONE,
        vote(0x5_2000, 12, 0x1_0068, Halt::Skip, true, None)
    ),
    clock!(
        GCC_AGGRE_UFS_PHY_AXI_CLK,
        Limits::NONE,
        gate(0x7_70f0, Halt::Voted, true, Some(GCC_UFS_PHY_AXI_CLK_SRC))
    ),
    clock!(
        GCC_AGGRE_UFS_PHY_AXI_HW_CTL_CLK,
        Limits::NONE,
        vote(
            0x7_70f0,
            1,
            0x7_70f0,
            Halt::Skip,
            true,
            Some(GCC_UFS_PHY_AXI_CLK_SRC)
        )
    ),
    clock!(
        GCC_AGGRE_USB3_PRIM_AXI_CLK,
        Limits::NONE,
        gate(
            0x3_9094,
            Halt::Voted,
            true,
            Some(GCC_USB30_PRIM_MASTER_CLK_SRC)
        )
    ),
    clock!(
        GCC_BOOT_ROM_AHB_CLK,
        Limits::NONE,
        vote(0x5_2010, 18, 0x3_8004, Halt::Voted, true, None)
    ),
    clock!(GCC_CAM_BIST_MCLK_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(GCC_CAMERA_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GCC_CAMERA_HF_AXI_CLK,
        Limits::NONE,
        gate(0x2_6014, Halt::Skip, true, None)
    ),
    clock!(
        GCC_CAMERA_SF_AXI_CLK,
        Limits::NONE,
        gate(0x2_6028, Halt::Skip, true, None)
    ),
    clock!(GCC_CAMERA_XO_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GCC_CFG_NOC_PCIE_ANOC_AHB_CLK,
        Limits::NONE,
        vote(0x5_2000, 20, 0x1_0050, Halt::Skip, true, None)
    ),
    clock!(
        GCC_CFG_NOC_USB3_PRIM_AXI_CLK,
        Limits::NONE,
        gate(
            0x3_9090,
            Halt::Voted,
            true,
            Some(GCC_USB30_PRIM_MASTER_CLK_SRC)
        )
    ),
    clock!(
        GCC_CNOC_PCIE_SF_AXI_CLK,
        Limits::NONE,
        vote(0x5_2008, 6, 0x1_0058, Halt::Voted, false, None)
    ),
    clock!(
        GCC_DDRSS_PCIE_SF_QTB_CLK,
        Limits::NONE,
        vote(0x5_2000, 19, 0x1_007c, Halt::Skip, true, None)
    ),
    clock!(GCC_DISP_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GCC_DISP_HF_AXI_CLK,
        Limits::NONE,
        gate(0x2_701c, Halt::Skip, false, None)
    ),
    clock!(
        GCC_DISP_SF_AXI_CLK,
        Limits::NONE,
        gate(0x2_7008, Halt::Skip, true, None)
    ),
    clock!(GCC_EVA_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GCC_EVA_AXI0_CLK,
        Limits::NONE,
        gate(0x9_f008, Halt::Skip, true, None)
    ),
    clock!(
        GCC_EVA_AXI0C_CLK,
        Limits::NONE,
        gate(0x9_f01c, Halt::Skip, true, None)
    ),
    clock!(GCC_EVA_XO_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GCC_GP1_CLK,
        Limits::NONE,
        gate(0x6_4000, Halt::Poll, false, Some(GCC_GP1_CLK_SRC))
    ),
    clock!(
        GCC_GP1_CLK_SRC,
        VDD_0,
        root(0, 0x6_4004, 16, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        GCC_GP2_CLK,
        Limits::NONE,
        gate(0x6_5000, Halt::Poll, false, Some(GCC_GP2_CLK_SRC))
    ),
    clock!(
        GCC_GP2_CLK_SRC,
        VDD_0,
        root(1, 0x6_5004, 16, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        GCC_GP3_CLK,
        Limits::NONE,
        gate(0x6_6000, Halt::Poll, false, Some(GCC_GP3_CLK_SRC))
    ),
    clock!(
        GCC_GP3_CLK_SRC,
        VDD_0,
        root(2, 0x6_6004, 16, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        GCC_GPLL0,
        VDD_1,
        pll(0x0, Some(0), Layout::Taycan(None), false, 600_000_000)
    ),
    clock!(GCC_GPLL0_OUT_EVEN, Limits::NONE, post(GCC_GPLL0, 2)),
    clock!(
        GCC_GPLL1,
        VDD_1,
        pll(0x1000, Some(1), Layout::Taycan(None), false, 0)
    ),
    clock!(
        GCC_GPLL4,
        VDD_1,
        pll(0x4000, Some(4), Layout::Taycan(None), false, 806_000_000)
    ),
    clock!(
        GCC_GPLL7,
        VDD_1,
        pll(0x7000, Some(7), Layout::Taycan(None), false, 500_000_000)
    ),
    clock!(
        GCC_GPLL9,
        VDD_1,
        pll(0x9000, Some(9), Layout::Taycan(None), false, 808_000_000)
    ),
    clock!(GCC_GPU_CFG_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GCC_GPU_GEMNOC_GFX_CLK,
        Limits::NONE,
        gate(0x7_1010, Halt::Voted, true, None)
    ),
    clock!(
        GCC_GPU_GPLL0_CLK_SRC,
        Limits::NONE,
        vote(0x5_2000, 15, 0x0, Halt::Delay, false, Some(GCC_GPLL0))
    ),
    clock!(
        GCC_GPU_GPLL0_DIV_CLK_SRC,
        Limits::NONE,
        vote(
            0x5_2000,
            16,
            0x0,
            Halt::Delay,
            false,
            Some(GCC_GPLL0_OUT_EVEN)
        )
    ),
    clock!(
        GCC_PCIE_0_AUX_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            3,
            0x6_b044,
            Halt::Voted,
            false,
            Some(GCC_PCIE_0_AUX_CLK_SRC)
        )
    ),
    clock!(
        GCC_PCIE_0_AUX_CLK_SRC,
        VDD_2,
        root(3, 0x6_b094, 16, true, false, MUX_1, Mode::Table, RATES_1)
    ),
    clock!(
        GCC_PCIE_0_CFG_AHB_CLK,
        Limits::NONE,
        vote(0x5_2008, 2, 0x6_b040, Halt::Voted, true, None)
    ),
    clock!(
        GCC_PCIE_0_MSTR_AXI_CLK,
        Limits::NONE,
        vote(0x5_2008, 1, 0x6_b030, Halt::Skip, true, None)
    ),
    clock!(
        GCC_PCIE_0_PHY_AUX_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            31,
            0x6_b054,
            Halt::Voted,
            false,
            Some(GCC_PCIE_0_PHY_AUX_CLK_SRC)
        )
    ),
    clock!(
        GCC_PCIE_0_PHY_AUX_CLK_SRC,
        VDD_2,
        root(4, 0x6_b0ac, 0, true, false, MUX_2, Mode::Table, RATES_1)
    ),
    clock!(
        GCC_PCIE_0_PHY_RCHNG_CLK,
        Limits::NONE,
        vote(
            0x5_2000,
            22,
            0x6_b074,
            Halt::Voted,
            false,
            Some(GCC_PCIE_0_PHY_RCHNG_CLK_SRC)
        )
    ),
    clock!(
        GCC_PCIE_0_PHY_RCHNG_CLK_SRC,
        VDD_3,
        root(5, 0x6_b078, 0, false, false, MUX_2, Mode::Table, RATES_2)
    ),
    clock!(
        GCC_PCIE_0_PIPE_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            4,
            0x6_b064,
            Halt::Skip,
            false,
            Some(GCC_PCIE_0_PIPE_CLK_SRC)
        )
    ),
    clock!(
        GCC_PCIE_0_PIPE_CLK_SRC,
        Limits::NONE,
        selector(6, 0x6_b090, MUX_3)
    ),
    clock!(
        GCC_PCIE_0_SLV_AXI_CLK,
        Limits::NONE,
        vote(0x5_2008, 0, 0x6_b020, Halt::Voted, true, None)
    ),
    clock!(
        GCC_PCIE_0_SLV_Q2A_AXI_CLK,
        Limits::NONE,
        vote(0x5_2008, 5, 0x6_b01c, Halt::Voted, false, None)
    ),
    clock!(GCC_PCIE_RSCC_CFG_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(GCC_PCIE_RSCC_XO_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GCC_PDM2_CLK,
        Limits::NONE,
        gate(0x3_300c, Halt::Poll, false, Some(GCC_PDM2_CLK_SRC))
    ),
    clock!(
        GCC_PDM2_CLK_SRC,
        VDD_4,
        root(7, 0x3_3010, 0, true, false, MUX_2, Mode::Table, RATES_3)
    ),
    clock!(
        GCC_PDM_AHB_CLK,
        Limits::NONE,
        gate(0x3_3004, Halt::Voted, true, None)
    ),
    clock!(
        GCC_PDM_XO4_CLK,
        Limits::NONE,
        gate(0x3_3008, Halt::Poll, false, None)
    ),
    clock!(GCC_QMIP_CAMERA_CMD_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(GCC_QMIP_CAMERA_NRT_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(GCC_QMIP_CAMERA_RT_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(GCC_QMIP_DISP_DCP_SF_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(GCC_QMIP_GPU_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(GCC_QMIP_PCIE_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(GCC_QMIP_VIDEO_CV_CPU_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(GCC_QMIP_VIDEO_CVP_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(GCC_QMIP_VIDEO_V_CPU_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(GCC_QMIP_VIDEO_VCODEC_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GCC_QUPV3_I2C_CORE_CLK,
        Limits::NONE,
        vote(0x5_2008, 8, 0x2_3004, Halt::Voted, false, None)
    ),
    clock!(
        GCC_QUPV3_I2C_S0_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            10,
            0x1_7004,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_I2C_S0_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_I2C_S0_CLK_SRC,
        VDD_5,
        root(8, 0x1_7008, 0, true, false, MUX_2, Mode::Table, RATES_1)
    ),
    clock!(
        GCC_QUPV3_I2C_S1_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            11,
            0x1_7020,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_I2C_S1_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_I2C_S1_CLK_SRC,
        VDD_5,
        root(9, 0x1_7024, 0, true, false, MUX_2, Mode::Table, RATES_1)
    ),
    clock!(
        GCC_QUPV3_I2C_S2_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            12,
            0x1_703c,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_I2C_S2_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_I2C_S2_CLK_SRC,
        VDD_5,
        root(10, 0x1_7040, 0, true, false, MUX_2, Mode::Table, RATES_1)
    ),
    clock!(
        GCC_QUPV3_I2C_S3_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            13,
            0x1_7058,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_I2C_S3_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_I2C_S3_CLK_SRC,
        VDD_5,
        root(11, 0x1_705c, 0, true, false, MUX_2, Mode::Table, RATES_1)
    ),
    clock!(
        GCC_QUPV3_I2C_S4_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            14,
            0x1_7074,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_I2C_S4_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_I2C_S4_CLK_SRC,
        VDD_5,
        root(12, 0x1_7078, 0, true, false, MUX_2, Mode::Table, RATES_1)
    ),
    clock!(
        GCC_QUPV3_I2C_S_AHB_CLK,
        Limits::NONE,
        vote(0x5_2008, 7, 0x2_3000, Halt::Voted, true, None)
    ),
    clock!(
        GCC_QUPV3_WRAP1_CORE_2X_CLK,
        Limits::NONE,
        vote(0x5_2008, 18, 0x2_315c, Halt::Voted, false, None)
    ),
    clock!(
        GCC_QUPV3_WRAP1_CORE_CLK,
        Limits::NONE,
        vote(0x5_2008, 19, 0x2_3148, Halt::Voted, false, None)
    ),
    clock!(
        GCC_QUPV3_WRAP1_QSPI_REF_CLK,
        Limits::NONE,
        vote(
            0x5_2010,
            29,
            0x1_88bc,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP1_QSPI_REF_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP1_QSPI_REF_CLK_SRC,
        VDD_6,
        root(13, 0x1_88c0, 16, true, true, MUX_4, Mode::Table, RATES_4)
    ),
    clock!(
        GCC_QUPV3_WRAP1_S0_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            22,
            0x1_8004,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP1_S0_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP1_S0_CLK_SRC,
        VDD_7,
        root(14, 0x1_8014, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP1_S1_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            23,
            0x1_8140,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP1_S1_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP1_S1_CLK_SRC,
        VDD_7,
        root(15, 0x1_8150, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP1_S2_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            24,
            0x1_827c,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP1_S2_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP1_S2_CLK_SRC,
        Limits::NONE,
        divider(0x1_828c, GCC_QUPV3_WRAP1_QSPI_REF_CLK_SRC, true)
    ),
    clock!(
        GCC_QUPV3_WRAP1_S3_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            25,
            0x1_8290,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP1_S3_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP1_S3_CLK_SRC,
        VDD_7,
        root(16, 0x1_82a0, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP1_S4_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            26,
            0x1_83cc,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP1_S4_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP1_S4_CLK_SRC,
        VDD_8,
        root(17, 0x1_83dc, 16, true, true, MUX_2, Mode::Table, RATES_6)
    ),
    clock!(
        GCC_QUPV3_WRAP1_S5_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            27,
            0x1_8508,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP1_S5_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP1_S5_CLK_SRC,
        VDD_7,
        root(18, 0x1_8518, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP1_S6_CLK,
        Limits::NONE,
        vote(
            0x5_2008,
            28,
            0x1_8644,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP1_S6_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP1_S6_CLK_SRC,
        VDD_7,
        root(19, 0x1_8654, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP1_S7_CLK,
        Limits::NONE,
        vote(
            0x5_2010,
            16,
            0x1_8780,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP1_S7_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP1_S7_CLK_SRC,
        VDD_8,
        root(20, 0x1_8790, 16, true, true, MUX_2, Mode::Table, RATES_6)
    ),
    clock!(
        GCC_QUPV3_WRAP2_CORE_2X_CLK,
        Limits::NONE,
        vote(0x5_2010, 3, 0x2_32b4, Halt::Voted, false, None)
    ),
    clock!(
        GCC_QUPV3_WRAP2_CORE_CLK,
        Limits::NONE,
        vote(0x5_2010, 0, 0x2_32a0, Halt::Voted, false, None)
    ),
    clock!(
        GCC_QUPV3_WRAP2_S0_CLK,
        Limits::NONE,
        vote(
            0x5_2010,
            4,
            0x1_e004,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP2_S0_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP2_S0_CLK_SRC,
        VDD_8,
        root(21, 0x1_e014, 16, true, true, MUX_2, Mode::Table, RATES_6)
    ),
    clock!(
        GCC_QUPV3_WRAP2_S1_CLK,
        Limits::NONE,
        vote(
            0x5_2010,
            5,
            0x1_e140,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP2_S1_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP2_S1_CLK_SRC,
        VDD_8,
        root(22, 0x1_e150, 16, true, true, MUX_2, Mode::Table, RATES_6)
    ),
    clock!(
        GCC_QUPV3_WRAP2_S2_CLK,
        Limits::NONE,
        vote(
            0x5_2010,
            6,
            0x1_e27c,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP2_S2_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP2_S2_CLK_SRC,
        VDD_8,
        root(23, 0x1_e28c, 16, true, true, MUX_2, Mode::Table, RATES_6)
    ),
    clock!(
        GCC_QUPV3_WRAP2_S3_CLK,
        Limits::NONE,
        vote(
            0x5_2010,
            7,
            0x1_e3b8,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP2_S3_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP2_S3_CLK_SRC,
        VDD_7,
        root(24, 0x1_e3c8, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP2_S4_CLK,
        Limits::NONE,
        vote(
            0x5_2010,
            8,
            0x1_e4f4,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP2_S4_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP2_S4_CLK_SRC,
        VDD_7,
        root(25, 0x1_e504, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP3_CORE_2X_CLK,
        Limits::NONE,
        vote(0x5_2018, 11, 0x2_340c, Halt::Voted, false, None)
    ),
    clock!(
        GCC_QUPV3_WRAP3_CORE_CLK,
        Limits::NONE,
        vote(0x5_2018, 10, 0x2_33f8, Halt::Voted, false, None)
    ),
    clock!(
        GCC_QUPV3_WRAP3_IBI_CTRL_0_CLK_SRC,
        VDD_9,
        root(26, 0xa_877c, 0, true, false, MUX_5, Mode::Table, RATES_7)
    ),
    clock!(
        GCC_QUPV3_WRAP3_IBI_CTRL_1_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            20,
            0xa_8774,
            Halt::Voted,
            true,
            Some(GCC_QUPV3_WRAP3_IBI_CTRL_0_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP3_IBI_CTRL_2_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            21,
            0xa_8778,
            Halt::Voted,
            true,
            Some(GCC_QUPV3_WRAP3_IBI_CTRL_0_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP3_S0_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            12,
            0xa_8004,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP3_S0_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP3_S0_CLK_SRC,
        VDD_7,
        root(27, 0xa_8014, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP3_S1_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            13,
            0xa_8140,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP3_S1_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP3_S1_CLK_SRC,
        VDD_8,
        root(28, 0xa_8150, 16, true, true, MUX_2, Mode::Table, RATES_6)
    ),
    clock!(
        GCC_QUPV3_WRAP3_S2_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            14,
            0xa_827c,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP3_S2_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP3_S2_CLK_SRC,
        VDD_8,
        root(29, 0xa_828c, 16, true, true, MUX_2, Mode::Table, RATES_6)
    ),
    clock!(
        GCC_QUPV3_WRAP3_S3_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            15,
            0xa_83b8,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP3_S3_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP3_S3_CLK_SRC,
        VDD_7,
        root(30, 0xa_83c8, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP3_S4_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            16,
            0xa_84f4,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP3_S4_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP3_S4_CLK_SRC,
        VDD_7,
        root(31, 0xa_8504, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP3_S5_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            17,
            0xa_8630,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP3_S5_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP3_S5_CLK_SRC,
        VDD_10,
        root(32, 0xa_8640, 16, true, true, MUX_2, Mode::Table, RATES_8)
    ),
    clock!(
        GCC_QUPV3_WRAP4_CORE_2X_CLK,
        Limits::NONE,
        vote(0x5_2018, 25, 0x2_3564, Halt::Voted, false, None)
    ),
    clock!(
        GCC_QUPV3_WRAP4_CORE_CLK,
        Limits::NONE,
        vote(0x5_2018, 24, 0x2_3550, Halt::Voted, false, None)
    ),
    clock!(
        GCC_QUPV3_WRAP4_S0_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            26,
            0xa_9004,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP4_S0_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP4_S0_CLK_SRC,
        VDD_8,
        root(33, 0xa_9014, 16, true, true, MUX_2, Mode::Table, RATES_6)
    ),
    clock!(
        GCC_QUPV3_WRAP4_S1_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            27,
            0xa_9140,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP4_S1_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP4_S1_CLK_SRC,
        VDD_8,
        root(34, 0xa_9150, 16, true, true, MUX_2, Mode::Table, RATES_6)
    ),
    clock!(
        GCC_QUPV3_WRAP4_S2_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            28,
            0xa_927c,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP4_S2_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP4_S2_CLK_SRC,
        VDD_8,
        root(35, 0xa_928c, 16, true, true, MUX_2, Mode::Table, RATES_6)
    ),
    clock!(
        GCC_QUPV3_WRAP4_S3_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            29,
            0xa_93b8,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP4_S3_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP4_S3_CLK_SRC,
        VDD_7,
        root(36, 0xa_93c8, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP4_S4_CLK,
        Limits::NONE,
        vote(
            0x5_2018,
            30,
            0xa_94f4,
            Halt::Voted,
            false,
            Some(GCC_QUPV3_WRAP4_S4_CLK_SRC)
        )
    ),
    clock!(
        GCC_QUPV3_WRAP4_S4_CLK_SRC,
        VDD_7,
        root(37, 0xa_9504, 16, true, true, MUX_2, Mode::Table, RATES_5)
    ),
    clock!(
        GCC_QUPV3_WRAP_1_M_AXI_CLK,
        Limits::NONE,
        vote(0x5_2008, 20, 0x2_3140, Halt::Voted, true, None)
    ),
    clock!(
        GCC_QUPV3_WRAP_1_S_AHB_CLK,
        Limits::NONE,
        vote(0x5_2008, 21, 0x2_3144, Halt::Voted, true, None)
    ),
    clock!(
        GCC_QUPV3_WRAP_2_M_AHB_CLK,
        Limits::NONE,
        vote(0x5_2010, 2, 0x2_3298, Halt::Voted, true, None)
    ),
    clock!(
        GCC_QUPV3_WRAP_2_S_AHB_CLK,
        Limits::NONE,
        vote(0x5_2010, 1, 0x2_329c, Halt::Voted, true, None)
    ),
    clock!(
        GCC_QUPV3_WRAP_3_IBI_1_AHB_CLK,
        Limits::NONE,
        vote(0x5_2018, 18, 0xa_876c, Halt::Voted, true, None)
    ),
    clock!(
        GCC_QUPV3_WRAP_3_IBI_2_AHB_CLK,
        Limits::NONE,
        vote(0x5_2018, 19, 0xa_8770, Halt::Voted, true, None)
    ),
    clock!(
        GCC_QUPV3_WRAP_3_M_AHB_CLK,
        Limits::NONE,
        vote(0x5_2018, 8, 0x2_33f0, Halt::Voted, true, None)
    ),
    clock!(
        GCC_QUPV3_WRAP_3_S_AHB_CLK,
        Limits::NONE,
        vote(0x5_2018, 9, 0x2_33f4, Halt::Voted, true, None)
    ),
    clock!(
        GCC_QUPV3_WRAP_4_M_AHB_CLK,
        Limits::NONE,
        vote(0x5_2018, 22, 0x2_3548, Halt::Voted, true, None)
    ),
    clock!(
        GCC_QUPV3_WRAP_4_S_AHB_CLK,
        Limits::NONE,
        vote(0x5_2018, 23, 0x2_354c, Halt::Voted, true, None)
    ),
    clock!(
        GCC_SDCC2_AHB_CLK,
        Limits::NONE,
        gate(0x1_4014, Halt::Poll, false, None)
    ),
    clock!(
        GCC_SDCC2_APPS_CLK,
        Limits::NONE,
        gate(0x1_4004, Halt::Poll, false, Some(GCC_SDCC2_APPS_CLK_SRC))
    ),
    clock!(
        GCC_SDCC2_APPS_CLK_SRC,
        VDD_11,
        root(38, 0x1_401c, 8, true, false, MUX_6, Mode::Table, RATES_9)
    ),
    clock!(
        GCC_SDCC4_AHB_CLK,
        Limits::NONE,
        gate(0x1_6014, Halt::Poll, false, None)
    ),
    clock!(
        GCC_SDCC4_APPS_CLK,
        Limits::NONE,
        gate(0x1_6004, Halt::Poll, false, Some(GCC_SDCC4_APPS_CLK_SRC))
    ),
    clock!(
        GCC_SDCC4_APPS_CLK_SRC,
        VDD_12,
        root(39, 0x1_601c, 8, true, false, MUX_2, Mode::Table, RATES_10)
    ),
    clock!(
        GCC_UFS_PHY_AHB_CLK,
        Limits::NONE,
        gate(0x7_7028, Halt::Voted, true, None)
    ),
    clock!(
        GCC_UFS_PHY_AXI_CLK,
        Limits::NONE,
        gate(0x7_7018, Halt::Voted, true, Some(GCC_UFS_PHY_AXI_CLK_SRC))
    ),
    clock!(
        GCC_UFS_PHY_AXI_CLK_SRC,
        VDD_13,
        root(40, 0x7_7034, 8, true, false, MUX_7, Mode::Table, RATES_11)
    ),
    clock!(
        GCC_UFS_PHY_AXI_HW_CTL_CLK,
        Limits::NONE,
        vote(
            0x7_7018,
            1,
            0x7_7018,
            Halt::Skip,
            true,
            Some(GCC_UFS_PHY_AXI_CLK_SRC)
        )
    ),
    clock!(
        GCC_UFS_PHY_ICE_CORE_CLK,
        Limits::NONE,
        gate(
            0x7_707c,
            Halt::Voted,
            true,
            Some(GCC_UFS_PHY_ICE_CORE_CLK_SRC)
        )
    ),
    clock!(
        GCC_UFS_PHY_ICE_CORE_CLK_SRC,
        VDD_13,
        root(41, 0x7_708c, 0, true, false, MUX_7, Mode::Table, RATES_12)
    ),
    clock!(
        GCC_UFS_PHY_ICE_CORE_HW_CTL_CLK,
        Limits::NONE,
        vote(
            0x7_707c,
            1,
            0x7_707c,
            Halt::Skip,
            true,
            Some(GCC_UFS_PHY_ICE_CORE_CLK_SRC)
        )
    ),
    clock!(
        GCC_UFS_PHY_PHY_AUX_CLK,
        Limits::NONE,
        gate(
            0x7_70bc,
            Halt::Voted,
            true,
            Some(GCC_UFS_PHY_PHY_AUX_CLK_SRC)
        )
    ),
    clock!(
        GCC_UFS_PHY_PHY_AUX_CLK_SRC,
        VDD_5,
        root(42, 0x7_70c0, 0, true, false, MUX_8, Mode::Table, RATES_13)
    ),
    clock!(
        GCC_UFS_PHY_PHY_AUX_HW_CTL_CLK,
        Limits::NONE,
        vote(
            0x7_70bc,
            1,
            0x7_70bc,
            Halt::Skip,
            true,
            Some(GCC_UFS_PHY_PHY_AUX_CLK_SRC)
        )
    ),
    clock!(
        GCC_UFS_PHY_RX_SYMBOL_0_CLK,
        Limits::NONE,
        gate(
            0x7_7030,
            Halt::Delay,
            false,
            Some(GCC_UFS_PHY_RX_SYMBOL_0_CLK_SRC)
        )
    ),
    clock!(
        GCC_UFS_PHY_RX_SYMBOL_0_CLK_SRC,
        Limits::NONE,
        selector(43, 0x7_7068, MUX_9)
    ),
    clock!(
        GCC_UFS_PHY_RX_SYMBOL_1_CLK,
        Limits::NONE,
        gate(
            0x7_70d8,
            Halt::Delay,
            false,
            Some(GCC_UFS_PHY_RX_SYMBOL_1_CLK_SRC)
        )
    ),
    clock!(
        GCC_UFS_PHY_RX_SYMBOL_1_CLK_SRC,
        Limits::NONE,
        selector(44, 0x7_70ec, MUX_10)
    ),
    clock!(
        GCC_UFS_PHY_TX_SYMBOL_0_CLK,
        Limits::NONE,
        gate(
            0x7_702c,
            Halt::Delay,
            false,
            Some(GCC_UFS_PHY_TX_SYMBOL_0_CLK_SRC)
        )
    ),
    clock!(
        GCC_UFS_PHY_TX_SYMBOL_0_CLK_SRC,
        Limits::NONE,
        selector(45, 0x7_7058, MUX_11)
    ),
    clock!(
        GCC_UFS_PHY_UNIPRO_CORE_CLK,
        Limits::NONE,
        gate(
            0x7_706c,
            Halt::Voted,
            true,
            Some(GCC_UFS_PHY_UNIPRO_CORE_CLK_SRC)
        )
    ),
    clock!(
        GCC_UFS_PHY_UNIPRO_CORE_CLK_SRC,
        VDD_13,
        root(46, 0x7_70a4, 0, true, false, MUX_7, Mode::Table, RATES_12)
    ),
    clock!(
        GCC_UFS_PHY_UNIPRO_CORE_HW_CTL_CLK,
        Limits::NONE,
        vote(
            0x7_706c,
            1,
            0x7_706c,
            Halt::Skip,
            true,
            Some(GCC_UFS_PHY_UNIPRO_CORE_CLK_SRC)
        )
    ),
    clock!(
        GCC_USB30_PRIM_MASTER_CLK,
        Limits::NONE,
        gate(
            0x3_9018,
            Halt::Poll,
            false,
            Some(GCC_USB30_PRIM_MASTER_CLK_SRC)
        )
    ),
    clock!(
        GCC_USB30_PRIM_MASTER_CLK_SRC,
        VDD_14,
        root(47, 0x3_9034, 8, true, false, MUX_2, Mode::Table, RATES_14)
    ),
    clock!(
        GCC_USB30_PRIM_MOCK_UTMI_CLK,
        Limits::NONE,
        gate(
            0x3_902c,
            Halt::Poll,
            false,
            Some(GCC_USB30_PRIM_MOCK_UTMI_POSTDIV_CLK_SRC)
        )
    ),
    clock!(
        GCC_USB30_PRIM_MOCK_UTMI_CLK_SRC,
        VDD_5,
        root(48, 0x3_904c, 0, true, false, MUX_2, Mode::Table, RATES_1)
    ),
    clock!(
        GCC_USB30_PRIM_MOCK_UTMI_POSTDIV_CLK_SRC,
        Limits::NONE,
        divider(0x3_9064, GCC_USB30_PRIM_MOCK_UTMI_CLK_SRC, true)
    ),
    clock!(
        GCC_USB30_PRIM_SLEEP_CLK,
        Limits::NONE,
        gate(0x3_9028, Halt::Poll, false, None)
    ),
    clock!(
        GCC_USB3_PRIM_PHY_AUX_CLK,
        Limits::NONE,
        gate(
            0x3_9068,
            Halt::Poll,
            false,
            Some(GCC_USB3_PRIM_PHY_AUX_CLK_SRC)
        )
    ),
    clock!(
        GCC_USB3_PRIM_PHY_AUX_CLK_SRC,
        VDD_5,
        root(49, 0x3_9078, 0, true, false, MUX_1, Mode::Table, RATES_1)
    ),
    clock!(
        GCC_USB3_PRIM_PHY_COM_AUX_CLK,
        Limits::NONE,
        gate(
            0x3_906c,
            Halt::Poll,
            false,
            Some(GCC_USB3_PRIM_PHY_AUX_CLK_SRC)
        )
    ),
    clock!(
        GCC_USB3_PRIM_PHY_PIPE_CLK,
        Limits::NONE,
        gate(
            0x3_9070,
            Halt::Delay,
            true,
            Some(GCC_USB3_PRIM_PHY_PIPE_CLK_SRC)
        )
    ),
    clock!(
        GCC_USB3_PRIM_PHY_PIPE_CLK_SRC,
        Limits::NONE,
        selector(50, 0x3_9074, MUX_12)
    ),
    clock!(GCC_VIDEO_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GCC_VIDEO_AXI0_CLK,
        Limits::NONE,
        gate(0x3_2018, Halt::Skip, true, None)
    ),
    clock!(
        GCC_VIDEO_AXI1_CLK,
        Limits::NONE,
        gate(0x3_202c, Halt::Skip, true, None)
    ),
    clock!(GCC_VIDEO_XO_CLK, Limits::NONE, Kind::Unused),
];
/// Block resets.
pub mod reset {
    /// camera bcr.
    pub const GCC_CAMERA_BCR: u16 = 0;
    /// display bcr.
    pub const GCC_DISPLAY_BCR: u16 = 1;
    /// eva axi0 clk ares.
    pub const GCC_EVA_AXI0_CLK_ARES: u16 = 2;
    /// eva axi0c clk ares.
    pub const GCC_EVA_AXI0C_CLK_ARES: u16 = 3;
    /// eva bcr.
    pub const GCC_EVA_BCR: u16 = 4;
    /// gpu bcr.
    pub const GCC_GPU_BCR: u16 = 5;
    /// pcie 0 bcr.
    pub const GCC_PCIE_0_BCR: u16 = 6;
    /// pcie 0 link down bcr.
    pub const GCC_PCIE_0_LINK_DOWN_BCR: u16 = 7;
    /// pcie 0 nocsr com phy bcr.
    pub const GCC_PCIE_0_NOCSR_COM_PHY_BCR: u16 = 8;
    /// pcie 0 phy bcr.
    pub const GCC_PCIE_0_PHY_BCR: u16 = 9;
    /// pcie 0 phy nocsr com phy bcr.
    pub const GCC_PCIE_0_PHY_NOCSR_COM_PHY_BCR: u16 = 10;
    /// pcie phy bcr.
    pub const GCC_PCIE_PHY_BCR: u16 = 11;
    /// pcie phy cfg ahb bcr.
    pub const GCC_PCIE_PHY_CFG_AHB_BCR: u16 = 12;
    /// pcie phy com bcr.
    pub const GCC_PCIE_PHY_COM_BCR: u16 = 13;
    /// pcie rscc bcr.
    pub const GCC_PCIE_RSCC_BCR: u16 = 14;
    /// pdm bcr.
    pub const GCC_PDM_BCR: u16 = 15;
    /// qupv3 wrapper 1 bcr.
    pub const GCC_QUPV3_WRAPPER_1_BCR: u16 = 16;
    /// qupv3 wrapper 2 bcr.
    pub const GCC_QUPV3_WRAPPER_2_BCR: u16 = 17;
    /// qupv3 wrapper 3 bcr.
    pub const GCC_QUPV3_WRAPPER_3_BCR: u16 = 18;
    /// qupv3 wrapper 4 bcr.
    pub const GCC_QUPV3_WRAPPER_4_BCR: u16 = 19;
    /// qupv3 wrapper i2c bcr.
    pub const GCC_QUPV3_WRAPPER_I2C_BCR: u16 = 20;
    /// qusb2phy prim bcr.
    pub const GCC_QUSB2PHY_PRIM_BCR: u16 = 21;
    /// qusb2phy sec bcr.
    pub const GCC_QUSB2PHY_SEC_BCR: u16 = 22;
    /// sdcc2 bcr.
    pub const GCC_SDCC2_BCR: u16 = 23;
    /// sdcc4 bcr.
    pub const GCC_SDCC4_BCR: u16 = 24;
    /// ufs phy bcr.
    pub const GCC_UFS_PHY_BCR: u16 = 25;
    /// usb30 prim bcr.
    pub const GCC_USB30_PRIM_BCR: u16 = 26;
    /// usb3 dp phy prim bcr.
    pub const GCC_USB3_DP_PHY_PRIM_BCR: u16 = 27;
    /// usb3 dp phy sec bcr.
    pub const GCC_USB3_DP_PHY_SEC_BCR: u16 = 28;
    /// usb3 phy prim bcr.
    pub const GCC_USB3_PHY_PRIM_BCR: u16 = 29;
    /// usb3 phy sec bcr.
    pub const GCC_USB3_PHY_SEC_BCR: u16 = 30;
    /// usb3phy phy prim bcr.
    pub const GCC_USB3PHY_PHY_PRIM_BCR: u16 = 31;
    /// usb3phy phy sec bcr.
    pub const GCC_USB3PHY_PHY_SEC_BCR: u16 = 32;
    /// video axi0 clk ares.
    pub const GCC_VIDEO_AXI0_CLK_ARES: u16 = 33;
    /// video axi1 clk ares.
    pub const GCC_VIDEO_AXI1_CLK_ARES: u16 = 34;
    /// video bcr.
    pub const GCC_VIDEO_BCR: u16 = 35;
    /// video xo clk ares.
    pub const GCC_VIDEO_XO_CLK_ARES: u16 = 36;
}
/// Reset registers in binding order.
pub const RESETS: [usize; 37] = [
    0x2_6000, 0x2_7000, 0x9_f008, 0x9_f01c, 0x9_f000, 0x7_1000, 0x6_b000, 0x6_c014, 0x6_c020,
    0x6_c01c, 0x6_c028, 0x6_f000, 0x6_f00c, 0x6_f010, 0x1_1000, 0x3_3000, 0x1_8000, 0x1_e000,
    0xa_8000, 0xa_9000, 0x1_7000, 0x1_2000, 0x1_2004, 0x1_4000, 0x1_6000, 0x7_7000, 0x3_9000,
    0x5_0008, 0x5_0014, 0x5_0000, 0x5_000c, 0x5_0004, 0x5_0010, 0x3_2018, 0x3_202c, 0x3_2000,
    0x3_2040,
];
/// Controller facts outside the descriptors.
pub(crate) const PROFILE: Profile = Profile {
    clocks: &CLOCKS,
    resets: &RESETS,
    ares: &[
        reset::GCC_EVA_AXI0_CLK_ARES,
        reset::GCC_EVA_AXI0C_CLK_ARES,
        reset::GCC_VIDEO_AXI0_CLK_ARES,
        reset::GCC_VIDEO_AXI1_CLK_ARES,
        reset::GCC_VIDEO_XO_CLK_ARES,
    ],
    votes: 0x5_2020,
    probe: &[
        Poke {
            offset: 0xa_0004,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x2_6004,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x2_603c,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x2_7004,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x9_f004,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x9_f024,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x7_1004,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x5_2010,
            mask: 0x10_0000,
            value: 0x10_0000,
        },
        Poke {
            offset: 0x5_2010,
            mask: 0x20_0000,
            value: 0x20_0000,
        },
        Poke {
            offset: 0x3_2004,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x3_2040,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x7_707c,
            mask: 0x4000,
            value: 0x4000,
        },
        Poke {
            offset: 0x6_b064,
            mask: 0x4000,
            value: 0x4000,
        },
        Poke {
            offset: 0x6_b064,
            mask: 0x2000,
            value: 0x2000,
        },
    ],
    mem: &[],
    kept: &[GCC_DISP_SF_AXI_CLK],
    crm: &[],
    window: 0x1f_4200,
    canoe: true,
};
