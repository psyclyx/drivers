// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/gcc-holi.c, vdd-level-holi.h and
// include/dt-bindings/clock/qcom,gcc-holi.h.
// Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
//! Holi GCC bindings, rate tables, voltage levels and register offsets.
use crate::tree::{
    Branch, Descriptor, Divider, Frequency, Halt, Init, Input, Kind, Layout, Limits, Mode, Mux,
    Pll, Post, Rail, Root, Source,
};
/// gpll0.
pub const GPLL0: u16 = 0;
/// gpll0 out even.
pub const GPLL0_OUT_EVEN: u16 = 1;
/// gpll0 out odd.
pub const GPLL0_OUT_ODD: u16 = 2;
/// gpll10.
pub const GPLL10: u16 = 3;
/// gpll10 out even (unassigned).
pub const GPLL10_OUT_EVEN: u16 = 4;
/// gpll11.
pub const GPLL11: u16 = 5;
/// gpll11 out even (unassigned).
pub const GPLL11_OUT_EVEN: u16 = 6;
/// gpll11 out odd (unassigned).
pub const GPLL11_OUT_ODD: u16 = 7;
/// gpll3.
pub const GPLL3: u16 = 8;
/// gpll3 out even.
pub const GPLL3_OUT_EVEN: u16 = 9;
/// gpll4.
pub const GPLL4: u16 = 10;
/// gpll4 out even (unassigned).
pub const GPLL4_OUT_EVEN: u16 = 11;
/// gpll5.
pub const GPLL5: u16 = 12;
/// gpll5 out even (unassigned).
pub const GPLL5_OUT_EVEN: u16 = 13;
/// gpll6.
pub const GPLL6: u16 = 14;
/// gpll6 out even.
pub const GPLL6_OUT_EVEN: u16 = 15;
/// gpll7.
pub const GPLL7: u16 = 16;
/// gpll7 out even (unassigned).
pub const GPLL7_OUT_EVEN: u16 = 17;
/// gpll8.
pub const GPLL8: u16 = 18;
/// gpll8 out even.
pub const GPLL8_OUT_EVEN: u16 = 19;
/// gpll9.
pub const GPLL9: u16 = 20;
/// gpll9 out main.
pub const GPLL9_OUT_MAIN: u16 = 21;
/// gpll9 out early.
pub const GPLL9_OUT_EARLY: u16 = 22;
/// ahb2phy csi clk.
pub const GCC_AHB2PHY_CSI_CLK: u16 = 23;
/// ahb2phy usb clk.
pub const GCC_AHB2PHY_USB_CLK: u16 = 24;
/// bimc gpu axi clk.
pub const GCC_BIMC_GPU_AXI_CLK: u16 = 25;
/// boot rom ahb clk.
pub const GCC_BOOT_ROM_AHB_CLK: u16 = 26;
/// cam throttle nrt clk.
pub const GCC_CAM_THROTTLE_NRT_CLK: u16 = 27;
/// cam throttle rt clk.
pub const GCC_CAM_THROTTLE_RT_CLK: u16 = 28;
/// camera ahb clk.
pub const GCC_CAMERA_AHB_CLK: u16 = 29;
/// camera xo clk.
pub const GCC_CAMERA_XO_CLK: u16 = 30;
/// camss axi clk.
pub const GCC_CAMSS_AXI_CLK: u16 = 31;
/// camss axi clk src.
pub const GCC_CAMSS_AXI_CLK_SRC: u16 = 32;
/// camss camnoc atb clk.
pub const GCC_CAMSS_CAMNOC_ATB_CLK: u16 = 33;
/// camss camnoc nts xo clk.
pub const GCC_CAMSS_CAMNOC_NTS_XO_CLK: u16 = 34;
/// camss cci 0 clk.
pub const GCC_CAMSS_CCI_0_CLK: u16 = 35;
/// camss cci 0 clk src.
pub const GCC_CAMSS_CCI_0_CLK_SRC: u16 = 36;
/// camss cci 1 clk.
pub const GCC_CAMSS_CCI_1_CLK: u16 = 37;
/// camss cci 1 clk src.
pub const GCC_CAMSS_CCI_1_CLK_SRC: u16 = 38;
/// camss cphy 0 clk.
pub const GCC_CAMSS_CPHY_0_CLK: u16 = 39;
/// camss cphy 1 clk.
pub const GCC_CAMSS_CPHY_1_CLK: u16 = 40;
/// camss cphy 2 clk.
pub const GCC_CAMSS_CPHY_2_CLK: u16 = 41;
/// camss cphy 3 clk.
pub const GCC_CAMSS_CPHY_3_CLK: u16 = 42;
/// camss csi0phytimer clk.
pub const GCC_CAMSS_CSI0PHYTIMER_CLK: u16 = 43;
/// camss csi0phytimer clk src.
pub const GCC_CAMSS_CSI0PHYTIMER_CLK_SRC: u16 = 44;
/// camss csi1phytimer clk.
pub const GCC_CAMSS_CSI1PHYTIMER_CLK: u16 = 45;
/// camss csi1phytimer clk src.
pub const GCC_CAMSS_CSI1PHYTIMER_CLK_SRC: u16 = 46;
/// camss csi2phytimer clk.
pub const GCC_CAMSS_CSI2PHYTIMER_CLK: u16 = 47;
/// camss csi2phytimer clk src.
pub const GCC_CAMSS_CSI2PHYTIMER_CLK_SRC: u16 = 48;
/// camss mclk0 clk.
pub const GCC_CAMSS_MCLK0_CLK: u16 = 49;
/// camss mclk0 clk src.
pub const GCC_CAMSS_MCLK0_CLK_SRC: u16 = 50;
/// camss mclk1 clk.
pub const GCC_CAMSS_MCLK1_CLK: u16 = 51;
/// camss mclk1 clk src.
pub const GCC_CAMSS_MCLK1_CLK_SRC: u16 = 52;
/// camss mclk2 clk.
pub const GCC_CAMSS_MCLK2_CLK: u16 = 53;
/// camss mclk2 clk src.
pub const GCC_CAMSS_MCLK2_CLK_SRC: u16 = 54;
/// camss mclk3 clk.
pub const GCC_CAMSS_MCLK3_CLK: u16 = 55;
/// camss mclk3 clk src.
pub const GCC_CAMSS_MCLK3_CLK_SRC: u16 = 56;
/// camss mclk4 clk src.
pub const GCC_CAMSS_MCLK4_CLK_SRC: u16 = 57;
/// camss nrt axi clk.
pub const GCC_CAMSS_NRT_AXI_CLK: u16 = 58;
/// camss ope ahb clk.
pub const GCC_CAMSS_OPE_AHB_CLK: u16 = 59;
/// camss ope ahb clk src.
pub const GCC_CAMSS_OPE_AHB_CLK_SRC: u16 = 60;
/// camss ope clk.
pub const GCC_CAMSS_OPE_CLK: u16 = 61;
/// camss ope clk src.
pub const GCC_CAMSS_OPE_CLK_SRC: u16 = 62;
/// camss rt axi clk.
pub const GCC_CAMSS_RT_AXI_CLK: u16 = 63;
/// camss tfe 0 clk.
pub const GCC_CAMSS_TFE_0_CLK: u16 = 64;
/// camss tfe 0 clk src.
pub const GCC_CAMSS_TFE_0_CLK_SRC: u16 = 65;
/// camss tfe 0 cphy rx clk.
pub const GCC_CAMSS_TFE_0_CPHY_RX_CLK: u16 = 66;
/// camss tfe 0 csid clk.
pub const GCC_CAMSS_TFE_0_CSID_CLK: u16 = 67;
/// camss tfe 0 csid clk src.
pub const GCC_CAMSS_TFE_0_CSID_CLK_SRC: u16 = 68;
/// camss tfe 1 clk.
pub const GCC_CAMSS_TFE_1_CLK: u16 = 69;
/// camss tfe 1 clk src.
pub const GCC_CAMSS_TFE_1_CLK_SRC: u16 = 70;
/// camss tfe 1 cphy rx clk.
pub const GCC_CAMSS_TFE_1_CPHY_RX_CLK: u16 = 71;
/// camss tfe 1 csid clk.
pub const GCC_CAMSS_TFE_1_CSID_CLK: u16 = 72;
/// camss tfe 1 csid clk src.
pub const GCC_CAMSS_TFE_1_CSID_CLK_SRC: u16 = 73;
/// camss tfe 2 clk.
pub const GCC_CAMSS_TFE_2_CLK: u16 = 74;
/// camss tfe 2 clk src.
pub const GCC_CAMSS_TFE_2_CLK_SRC: u16 = 75;
/// camss tfe 2 cphy rx clk.
pub const GCC_CAMSS_TFE_2_CPHY_RX_CLK: u16 = 76;
/// camss tfe 2 csid clk.
pub const GCC_CAMSS_TFE_2_CSID_CLK: u16 = 77;
/// camss tfe 2 csid clk src.
pub const GCC_CAMSS_TFE_2_CSID_CLK_SRC: u16 = 78;
/// camss tfe cphy rx clk src.
pub const GCC_CAMSS_TFE_CPHY_RX_CLK_SRC: u16 = 79;
/// camss top ahb clk.
pub const GCC_CAMSS_TOP_AHB_CLK: u16 = 80;
/// camss top ahb clk src.
pub const GCC_CAMSS_TOP_AHB_CLK_SRC: u16 = 81;
/// cfg noc usb3 prim axi clk.
pub const GCC_CFG_NOC_USB3_PRIM_AXI_CLK: u16 = 82;
/// cpuss ahb clk src.
pub const GCC_CPUSS_AHB_CLK_SRC: u16 = 83;
/// cpuss ahb postdiv clk src.
pub const GCC_CPUSS_AHB_POSTDIV_CLK_SRC: u16 = 84;
/// cpuss gnoc clk.
pub const GCC_CPUSS_GNOC_CLK: u16 = 85;
/// disp ahb clk.
pub const GCC_DISP_AHB_CLK: u16 = 86;
/// disp gpll0 div clk src.
pub const GCC_DISP_GPLL0_DIV_CLK_SRC: u16 = 87;
/// disp hf axi clk.
pub const GCC_DISP_HF_AXI_CLK: u16 = 88;
/// disp sleep clk.
pub const GCC_DISP_SLEEP_CLK: u16 = 89;
/// disp throttle core clk.
pub const GCC_DISP_THROTTLE_CORE_CLK: u16 = 90;
/// disp xo clk.
pub const GCC_DISP_XO_CLK: u16 = 91;
/// gp1 clk.
pub const GCC_GP1_CLK: u16 = 92;
/// gp1 clk src.
pub const GCC_GP1_CLK_SRC: u16 = 93;
/// gp2 clk.
pub const GCC_GP2_CLK: u16 = 94;
/// gp2 clk src.
pub const GCC_GP2_CLK_SRC: u16 = 95;
/// gp3 clk.
pub const GCC_GP3_CLK: u16 = 96;
/// gp3 clk src.
pub const GCC_GP3_CLK_SRC: u16 = 97;
/// gpu cfg ahb clk.
pub const GCC_GPU_CFG_AHB_CLK: u16 = 98;
/// gpu gpll0 clk src.
pub const GCC_GPU_GPLL0_CLK_SRC: u16 = 99;
/// gpu gpll0 div clk src.
pub const GCC_GPU_GPLL0_DIV_CLK_SRC: u16 = 100;
/// gpu memnoc gfx clk.
pub const GCC_GPU_MEMNOC_GFX_CLK: u16 = 101;
/// gpu snoc dvm gfx clk.
pub const GCC_GPU_SNOC_DVM_GFX_CLK: u16 = 102;
/// gpu throttle core clk.
pub const GCC_GPU_THROTTLE_CORE_CLK: u16 = 103;
/// gpu throttle xo clk (unassigned).
pub const GCC_GPU_THROTTLE_XO_CLK: u16 = 104;
/// pdm2 clk.
pub const GCC_PDM2_CLK: u16 = 105;
/// pdm2 clk src.
pub const GCC_PDM2_CLK_SRC: u16 = 106;
/// pdm ahb clk.
pub const GCC_PDM_AHB_CLK: u16 = 107;
/// pdm xo4 clk.
pub const GCC_PDM_XO4_CLK: u16 = 108;
/// prng ahb clk.
pub const GCC_PRNG_AHB_CLK: u16 = 109;
/// qmip camera nrt ahb clk.
pub const GCC_QMIP_CAMERA_NRT_AHB_CLK: u16 = 110;
/// qmip camera rt ahb clk.
pub const GCC_QMIP_CAMERA_RT_AHB_CLK: u16 = 111;
/// qmip disp ahb clk.
pub const GCC_QMIP_DISP_AHB_CLK: u16 = 112;
/// qmip gpu cfg ahb clk.
pub const GCC_QMIP_GPU_CFG_AHB_CLK: u16 = 113;
/// qmip video vcodec ahb clk.
pub const GCC_QMIP_VIDEO_VCODEC_AHB_CLK: u16 = 114;
/// qupv3 wrap0 core 2x clk.
pub const GCC_QUPV3_WRAP0_CORE_2X_CLK: u16 = 115;
/// qupv3 wrap0 core clk.
pub const GCC_QUPV3_WRAP0_CORE_CLK: u16 = 116;
/// qupv3 wrap0 s0 clk.
pub const GCC_QUPV3_WRAP0_S0_CLK: u16 = 117;
/// qupv3 wrap0 s0 clk src.
pub const GCC_QUPV3_WRAP0_S0_CLK_SRC: u16 = 118;
/// qupv3 wrap0 s1 clk.
pub const GCC_QUPV3_WRAP0_S1_CLK: u16 = 119;
/// qupv3 wrap0 s1 clk src.
pub const GCC_QUPV3_WRAP0_S1_CLK_SRC: u16 = 120;
/// qupv3 wrap0 s2 clk.
pub const GCC_QUPV3_WRAP0_S2_CLK: u16 = 121;
/// qupv3 wrap0 s2 clk src.
pub const GCC_QUPV3_WRAP0_S2_CLK_SRC: u16 = 122;
/// qupv3 wrap0 s3 clk.
pub const GCC_QUPV3_WRAP0_S3_CLK: u16 = 123;
/// qupv3 wrap0 s3 clk src.
pub const GCC_QUPV3_WRAP0_S3_CLK_SRC: u16 = 124;
/// qupv3 wrap0 s4 clk.
pub const GCC_QUPV3_WRAP0_S4_CLK: u16 = 125;
/// qupv3 wrap0 s4 clk src.
pub const GCC_QUPV3_WRAP0_S4_CLK_SRC: u16 = 126;
/// qupv3 wrap0 s5 clk.
pub const GCC_QUPV3_WRAP0_S5_CLK: u16 = 127;
/// qupv3 wrap0 s5 clk src.
pub const GCC_QUPV3_WRAP0_S5_CLK_SRC: u16 = 128;
/// qupv3 wrap1 core 2x clk.
pub const GCC_QUPV3_WRAP1_CORE_2X_CLK: u16 = 129;
/// qupv3 wrap1 core clk.
pub const GCC_QUPV3_WRAP1_CORE_CLK: u16 = 130;
/// qupv3 wrap1 s0 clk.
pub const GCC_QUPV3_WRAP1_S0_CLK: u16 = 131;
/// qupv3 wrap1 s0 clk src.
pub const GCC_QUPV3_WRAP1_S0_CLK_SRC: u16 = 132;
/// qupv3 wrap1 s1 clk.
pub const GCC_QUPV3_WRAP1_S1_CLK: u16 = 133;
/// qupv3 wrap1 s1 clk src.
pub const GCC_QUPV3_WRAP1_S1_CLK_SRC: u16 = 134;
/// qupv3 wrap1 s2 clk.
pub const GCC_QUPV3_WRAP1_S2_CLK: u16 = 135;
/// qupv3 wrap1 s2 clk src.
pub const GCC_QUPV3_WRAP1_S2_CLK_SRC: u16 = 136;
/// qupv3 wrap1 s3 clk.
pub const GCC_QUPV3_WRAP1_S3_CLK: u16 = 137;
/// qupv3 wrap1 s3 clk src.
pub const GCC_QUPV3_WRAP1_S3_CLK_SRC: u16 = 138;
/// qupv3 wrap1 s4 clk.
pub const GCC_QUPV3_WRAP1_S4_CLK: u16 = 139;
/// qupv3 wrap1 s4 clk src.
pub const GCC_QUPV3_WRAP1_S4_CLK_SRC: u16 = 140;
/// qupv3 wrap1 s5 clk.
pub const GCC_QUPV3_WRAP1_S5_CLK: u16 = 141;
/// qupv3 wrap1 s5 clk src.
pub const GCC_QUPV3_WRAP1_S5_CLK_SRC: u16 = 142;
/// qupv3 wrap 0 m ahb clk.
pub const GCC_QUPV3_WRAP_0_M_AHB_CLK: u16 = 143;
/// qupv3 wrap 0 s ahb clk.
pub const GCC_QUPV3_WRAP_0_S_AHB_CLK: u16 = 144;
/// qupv3 wrap 1 m ahb clk.
pub const GCC_QUPV3_WRAP_1_M_AHB_CLK: u16 = 145;
/// qupv3 wrap 1 s ahb clk.
pub const GCC_QUPV3_WRAP_1_S_AHB_CLK: u16 = 146;
/// sdcc1 ahb clk.
pub const GCC_SDCC1_AHB_CLK: u16 = 147;
/// sdcc1 apps clk.
pub const GCC_SDCC1_APPS_CLK: u16 = 148;
/// sdcc1 apps clk src.
pub const GCC_SDCC1_APPS_CLK_SRC: u16 = 149;
/// sdcc1 ice core clk.
pub const GCC_SDCC1_ICE_CORE_CLK: u16 = 150;
/// sdcc1 ice core clk src.
pub const GCC_SDCC1_ICE_CORE_CLK_SRC: u16 = 151;
/// sdcc2 ahb clk.
pub const GCC_SDCC2_AHB_CLK: u16 = 152;
/// sdcc2 apps clk.
pub const GCC_SDCC2_APPS_CLK: u16 = 153;
/// sdcc2 apps clk src.
pub const GCC_SDCC2_APPS_CLK_SRC: u16 = 154;
/// sys noc cpuss ahb clk.
pub const GCC_SYS_NOC_CPUSS_AHB_CLK: u16 = 155;
/// sys noc ufs phy axi clk.
pub const GCC_SYS_NOC_UFS_PHY_AXI_CLK: u16 = 156;
/// sys noc usb3 prim axi clk.
pub const GCC_SYS_NOC_USB3_PRIM_AXI_CLK: u16 = 157;
/// ufs phy ahb clk.
pub const GCC_UFS_PHY_AHB_CLK: u16 = 158;
/// ufs phy axi clk.
pub const GCC_UFS_PHY_AXI_CLK: u16 = 159;
/// ufs phy axi clk src.
pub const GCC_UFS_PHY_AXI_CLK_SRC: u16 = 160;
/// ufs phy ice core clk.
pub const GCC_UFS_PHY_ICE_CORE_CLK: u16 = 161;
/// ufs phy ice core clk src.
pub const GCC_UFS_PHY_ICE_CORE_CLK_SRC: u16 = 162;
/// ufs phy phy aux clk.
pub const GCC_UFS_PHY_PHY_AUX_CLK: u16 = 163;
/// ufs phy phy aux clk src.
pub const GCC_UFS_PHY_PHY_AUX_CLK_SRC: u16 = 164;
/// ufs phy rx symbol 0 clk.
pub const GCC_UFS_PHY_RX_SYMBOL_0_CLK: u16 = 165;
/// ufs phy tx symbol 0 clk.
pub const GCC_UFS_PHY_TX_SYMBOL_0_CLK: u16 = 166;
/// ufs phy unipro core clk.
pub const GCC_UFS_PHY_UNIPRO_CORE_CLK: u16 = 167;
/// ufs phy unipro core clk src.
pub const GCC_UFS_PHY_UNIPRO_CORE_CLK_SRC: u16 = 168;
/// usb30 prim master clk.
pub const GCC_USB30_PRIM_MASTER_CLK: u16 = 169;
/// usb30 prim master clk src.
pub const GCC_USB30_PRIM_MASTER_CLK_SRC: u16 = 170;
/// usb30 prim mock utmi clk.
pub const GCC_USB30_PRIM_MOCK_UTMI_CLK: u16 = 171;
/// usb30 prim mock utmi clk src.
pub const GCC_USB30_PRIM_MOCK_UTMI_CLK_SRC: u16 = 172;
/// usb30 prim mock utmi postdiv clk src.
pub const GCC_USB30_PRIM_MOCK_UTMI_POSTDIV_CLK_SRC: u16 = 173;
/// usb30 prim sleep clk.
pub const GCC_USB30_PRIM_SLEEP_CLK: u16 = 174;
/// usb3 prim clkref clk.
pub const GCC_USB3_PRIM_CLKREF_CLK: u16 = 175;
/// usb3 prim phy aux clk src.
pub const GCC_USB3_PRIM_PHY_AUX_CLK_SRC: u16 = 176;
/// usb3 prim phy com aux clk.
pub const GCC_USB3_PRIM_PHY_COM_AUX_CLK: u16 = 177;
/// usb3 prim phy pipe clk.
pub const GCC_USB3_PRIM_PHY_PIPE_CLK: u16 = 178;
/// vcodec0 axi clk.
pub const GCC_VCODEC0_AXI_CLK: u16 = 179;
/// venus ahb clk.
pub const GCC_VENUS_AHB_CLK: u16 = 180;
/// venus ctl axi clk.
pub const GCC_VENUS_CTL_AXI_CLK: u16 = 181;
/// video ahb clk.
pub const GCC_VIDEO_AHB_CLK: u16 = 182;
/// video axi0 clk.
pub const GCC_VIDEO_AXI0_CLK: u16 = 183;
/// video throttle core clk.
pub const GCC_VIDEO_THROTTLE_CORE_CLK: u16 = 184;
/// video vcodec0 sys clk.
pub const GCC_VIDEO_VCODEC0_SYS_CLK: u16 = 185;
/// video venus clk src.
pub const GCC_VIDEO_VENUS_CLK_SRC: u16 = 186;
/// video venus ctl clk.
pub const GCC_VIDEO_VENUS_CTL_CLK: u16 = 187;
/// video xo clk.
pub const GCC_VIDEO_XO_CLK: u16 = 188;
/// ufs mem clkref clk.
pub const GCC_UFS_MEM_CLKREF_CLK: u16 = 189;
/// rx5 pcie clkref en clk.
pub const GCC_RX5_PCIE_CLKREF_EN_CLK: u16 = 190;
/// disp gpll0 clk src.
pub const GCC_DISP_GPLL0_CLK_SRC: u16 = 191;
/// camss csi3phytimer clk.
pub const GCC_CAMSS_CSI3PHYTIMER_CLK: u16 = 192;
/// camss csi3phytimer clk src.
pub const GCC_CAMSS_CSI3PHYTIMER_CLK_SRC: u16 = 193;
/// camss mclk4 clk.
pub const GCC_CAMSS_MCLK4_CLK: u16 = 194;
/// Reset binding numbers.
pub mod reset {
    /// camss ope bcr.
    pub const GCC_CAMSS_OPE_BCR: u16 = 0;
    /// camss tfe bcr.
    pub const GCC_CAMSS_TFE_BCR: u16 = 1;
    /// camss top bcr.
    pub const GCC_CAMSS_TOP_BCR: u16 = 2;
    /// gpu bcr.
    pub const GCC_GPU_BCR: u16 = 3;
    /// mmss bcr.
    pub const GCC_MMSS_BCR: u16 = 4;
    /// pdm bcr.
    pub const GCC_PDM_BCR: u16 = 5;
    /// prng bcr.
    pub const GCC_PRNG_BCR: u16 = 6;
    /// qupv3 wrapper 0 bcr.
    pub const GCC_QUPV3_WRAPPER_0_BCR: u16 = 7;
    /// qupv3 wrapper 1 bcr.
    pub const GCC_QUPV3_WRAPPER_1_BCR: u16 = 8;
    /// qusb2phy prim bcr.
    pub const GCC_QUSB2PHY_PRIM_BCR: u16 = 9;
    /// qusb2phy sec bcr.
    pub const GCC_QUSB2PHY_SEC_BCR: u16 = 10;
    /// sdcc1 bcr.
    pub const GCC_SDCC1_BCR: u16 = 11;
    /// sdcc2 bcr.
    pub const GCC_SDCC2_BCR: u16 = 12;
    /// ufs phy bcr.
    pub const GCC_UFS_PHY_BCR: u16 = 13;
    /// usb30 prim bcr.
    pub const GCC_USB30_PRIM_BCR: u16 = 14;
    /// usb phy cfg ahb2phy bcr.
    pub const GCC_USB_PHY_CFG_AHB2PHY_BCR: u16 = 15;
    /// vcodec0 bcr.
    pub const GCC_VCODEC0_BCR: u16 = 16;
    /// venus bcr.
    pub const GCC_VENUS_BCR: u16 = 17;
    /// video interface bcr.
    pub const GCC_VIDEO_INTERFACE_BCR: u16 = 18;
    /// usb3 dp phy prim bcr.
    pub const GCC_USB3_DP_PHY_PRIM_BCR: u16 = 19;
    /// usb3 phy prim sp0 bcr.
    pub const GCC_USB3_PHY_PRIM_SP0_BCR: u16 = 20;
}
/// Block reset register offsets, ordered by reset binding.
pub const RESETS: [usize; 21] = [
    0x5_5000, 0x5_2000, 0x5_8000, 0x3_6000, 0x1_7000, 0x2_0000, 0x2_1000, 0x1_f000, 0x5_3000,
    0x1_c000, 0x1_c004, 0x3_8000, 0x1_e000, 0x4_5000, 0x1_a000, 0x1_d000, 0x5_8094, 0x5_8078,
    0x6_e000, 0x1_b020, 0x1_b000,
];
const VDD_0: Limits = Limits::new(
    Rail::Cx,
    &[
        (615_000_000, 48),
        (1_066_000_000, 128),
        (1_600_000_000, 192),
        (2_000_000_000, 256),
    ],
);
const VDD_1: Limits = Limits::new(
    Rail::Mx,
    &[
        (615_000_000, 48),
        (1_066_000_000, 128),
        (1_600_000_000, 192),
        (2_000_000_000, 256),
    ],
);
const GPLL10_INIT: Init = Init {
    l: 0x3c,
    alpha: 0x0,
    cal: 0x36,
    config: 0x2048_5699,
    config_hi: 0x2067,
    test: 0x4000_0000,
    test_hi: 0x2,
    user: 0x1,
    user_hi: 0x4805,
};
const GPLL11_INIT: Init = Init {
    l: 0x1b,
    alpha: 0xb555,
    cal: 0x25,
    config: 0x2048_5699,
    config_hi: 0x2067,
    test: 0x4000_0000,
    test_hi: 0x2,
    user: 0x1,
    user_hi: 0x4805,
};
const GPLL8_INIT: Init = Init {
    l: 0x15,
    alpha: 0xe000,
    cal: 0x2a,
    config: 0x2048_5699,
    config_hi: 0x2067,
    test: 0x4000_0000,
    test_hi: 0x2,
    user: 0x103,
    user_hi: 0x4805,
};
const VDD_2: Limits = Limits::new(
    Rail::Mx,
    &[
        (1_200_000_000, 48),
        (1_800_000_000, 64),
        (2_400_000_000, 128),
        (3_000_000_000, 256),
        (3_300_000_000, 384),
    ],
);
const GPLL9_INIT: Init = Init {
    l: 0x64,
    alpha: 0x0,
    cal: 0x0,
    config: 0x2000_0800,
    config_hi: 0x4000_03d2,
    test: 0x400_0400,
    test_hi: 0x4000,
    user: 0x309,
    user_hi: 0x0,
};
const VDD_3: Limits = Limits::new(
    Rail::Cx,
    &[
        (19_200_000, 64),
        (150_000_000, 128),
        (240_000_000, 192),
        (300_000_000, 256),
    ],
);
const VDD_4: Limits = Limits::new(Rail::Cx, &[(19_200_000, 64), (37_500_000, 128)]);
const VDD_5: Limits = Limits::new(
    Rail::Cx,
    &[(19_200_000, 64), (200_000_000, 128), (268_800_000, 256)],
);
const VDD_6: Limits = Limits::new(Rail::Cx, &[(64_000_000, 64)]);
const VDD_7: Limits = Limits::new(
    Rail::Cx,
    &[(19_200_000, 64), (171_428_571, 128), (240_000_000, 256)],
);
const VDD_8: Limits = Limits::new(
    Rail::Cx,
    &[
        (19_200_000, 64),
        (200_000_000, 128),
        (266_600_000, 192),
        (480_000_000, 256),
        (580_000_000, 384),
    ],
);
const VDD_9: Limits = Limits::new(
    Rail::Cx,
    &[
        (19_200_000, 64),
        (300_000_000, 128),
        (460_800_000, 192),
        (576_000_000, 256),
    ],
);
const VDD_10: Limits = Limits::new(
    Rail::Cx,
    &[
        (19_200_000, 64),
        (300_000_000, 128),
        (426_400_000, 192),
        (466_500_000, 256),
    ],
);
const VDD_11: Limits = Limits::new(
    Rail::Cx,
    &[
        (19_200_000, 64),
        (240_000_000, 128),
        (341_333_333, 192),
        (384_000_000, 384),
    ],
);
const VDD_12: Limits = Limits::new(Rail::Cx, &[(19_200_000, 64), (80_000_000, 128)]);
const VDD_13: Limits = Limits::new(
    Rail::Cx,
    &[(50_000_000, 64), (100_000_000, 128), (200_000_000, 256)],
);
const VDD_14: Limits = Limits::new(Rail::Cx, &[(19_200_000, 64), (60_000_000, 128)]);
const VDD_15: Limits = Limits::new(
    Rail::Cx,
    &[(75_000_000, 64), (100_000_000, 128), (128_000_000, 256)],
);
const VDD_16: Limits = Limits::new(Rail::Cx, &[(100_000_000, 64), (384_000_000, 192)]);
const VDD_17: Limits = Limits::new(
    Rail::Cx,
    &[(100_000_000, 64), (150_000_000, 128), (300_000_000, 192)],
);
const VDD_18: Limits = Limits::new(Rail::Cx, &[(100_000_000, 64), (202_000_000, 192)]);
const VDD_19: Limits = Limits::new(
    Rail::Cx,
    &[
        (50_000_000, 64),
        (100_000_000, 128),
        (200_000_000, 256),
        (240_000_000, 384),
    ],
);
const VDD_20: Limits = Limits::new(
    Rail::Cx,
    &[(75_000_000, 64), (150_000_000, 128), (300_000_000, 256)],
);
const VDD_21: Limits = Limits::new(Rail::Cx, &[(19_200_000, 64)]);
const VDD_22: Limits = Limits::new(
    Rail::Cx,
    &[(37_500_000, 64), (75_000_000, 128), (150_000_000, 256)],
);
const VDD_23: Limits = Limits::new(
    Rail::Cx,
    &[
        (66_666_667, 64),
        (133_333_333, 128),
        (200_000_000, 256),
        (240_000_000, 384),
    ],
);
const VDD_24: Limits = Limits::new(
    Rail::Cx,
    &[
        (133_000_000, 64),
        (240_000_000, 128),
        (300_000_000, 192),
        (384_000_000, 256),
    ],
);
const MUX_8: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL0_OUT_EVEN)),
    Mux(3, Source::Local(GPLL10)),
    Mux(5, Source::Local(GPLL4)),
    Mux(6, Source::Local(GPLL3)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_9: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL0_OUT_EVEN)),
    Mux(3, Source::Local(GPLL10)),
    Mux(4, Source::Local(GPLL9_OUT_MAIN)),
    Mux(5, Source::Local(GPLL8_OUT_EVEN)),
    Mux(6, Source::Local(GPLL3)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_4: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL0_OUT_EVEN)),
    Mux(4, Source::Local(GPLL0_OUT_ODD)),
    Mux(5, Source::Local(GPLL4)),
    Mux(6, Source::Local(GPLL3_OUT_EVEN)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_3: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL9_OUT_EARLY)),
    Mux(3, Source::Local(GPLL10)),
    Mux(4, Source::Local(GPLL9_OUT_MAIN)),
    Mux(6, Source::Local(GPLL3_OUT_EVEN)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_10: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL8)),
    Mux(3, Source::Local(GPLL10)),
    Mux(4, Source::Local(GPLL9_OUT_MAIN)),
    Mux(5, Source::Local(GPLL8_OUT_EVEN)),
    Mux(6, Source::Local(GPLL3)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_5: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL8)),
    Mux(3, Source::Local(GPLL10)),
    Mux(4, Source::Local(GPLL9_OUT_MAIN)),
    Mux(5, Source::Local(GPLL8_OUT_EVEN)),
    Mux(6, Source::Local(GPLL3_OUT_EVEN)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_6: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL8)),
    Mux(3, Source::Local(GPLL5)),
    Mux(4, Source::Local(GPLL9_OUT_MAIN)),
    Mux(5, Source::Local(GPLL8_OUT_EVEN)),
    Mux(6, Source::Local(GPLL3)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_11: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL8)),
    Mux(3, Source::Local(GPLL10)),
    Mux(4, Source::Local(GPLL6)),
    Mux(6, Source::Local(GPLL3_OUT_EVEN)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_2_AO: &[Mux] = &[
    Mux(0, Source::Input(Input::XoAlways)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL0_OUT_EVEN)),
    Mux(4, Source::Local(GPLL0_OUT_ODD)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_7: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL0_OUT_EVEN)),
    Mux(4, Source::Local(GPLL0_OUT_ODD)),
    Mux(5, Source::Input(Input::Sleep)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_0: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL0_OUT_EVEN)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_1: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL0_OUT_EVEN)),
    Mux(4, Source::Local(GPLL6_OUT_EVEN)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_12: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL0_OUT_EVEN)),
    Mux(3, Source::Local(GPLL7)),
    Mux(5, Source::Local(GPLL4)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_2: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPLL0)),
    Mux(2, Source::Local(GPLL0_OUT_EVEN)),
    Mux(4, Source::Local(GPLL0_OUT_ODD)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_13: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(5, Source::Input(Input::Sleep)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_14: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(2, Source::Local(GPLL11)),
    Mux(3, Source::Local(GPLL11)),
    Mux(7, Source::Input(Input::Test)),
];
const FTBL_GCC_CAMSS_AXI_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(150_000_000, 2, 3, 0, 0),
    Frequency::new(240_000_000, 1, 4, 0, 0),
    Frequency::new(300_000_000, 2, 1, 0, 0),
];
const FTBL_GCC_CAMSS_CCI_0_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(37_500_000, 2, 15, 0, 0),
];
const FTBL_GCC_CAMSS_CSI0PHYTIMER_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(100_000_000, 4, 3, 0, 0),
    Frequency::new(200_000_000, 4, 1, 0, 0),
    Frequency::new(268_800_000, 5, 5, 0, 0),
];
const FTBL_GCC_CAMSS_MCLK0_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(24_000_000, 4, 1, 1, 20),
    Frequency::new(64_000_000, 2, 29, 0, 0),
];
const FTBL_GCC_CAMSS_OPE_AHB_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(171_428_571, 1, 6, 0, 0),
    Frequency::new(240_000_000, 1, 4, 0, 0),
];
const FTBL_GCC_CAMSS_OPE_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(200_000_000, 5, 3, 0, 0),
    Frequency::new(266_600_000, 5, 1, 0, 0),
    Frequency::new(480_000_000, 5, 1, 0, 0),
    Frequency::new(580_000_000, 5, 1, 0, 0),
];
const FTBL_GCC_CAMSS_TFE_0_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(120_000_000, 1, 9, 0, 0),
    Frequency::new(133_333_333, 1, 8, 0, 0),
    Frequency::new(137_142_857, 4, 6, 0, 0),
    Frequency::new(150_000_000, 1, 7, 0, 0),
    Frequency::new(160_000_000, 4, 5, 0, 0),
    Frequency::new(171_428_571, 1, 6, 0, 0),
    Frequency::new(192_000_000, 4, 4, 0, 0),
    Frequency::new(200_000_000, 1, 5, 0, 0),
    Frequency::new(240_000_000, 1, 4, 0, 0),
    Frequency::new(300_000_000, 1, 3, 0, 0),
    Frequency::new(329_142_857, 3, 6, 0, 0),
    Frequency::new(384_000_000, 3, 5, 0, 0),
    Frequency::new(460_800_000, 3, 4, 0, 0),
    Frequency::new(576_000_000, 3, 3, 0, 0),
];
const FTBL_GCC_CAMSS_TFE_0_CSID_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(120_000_000, 1, 9, 0, 0),
    Frequency::new(300_000_000, 1, 3, 0, 0),
    Frequency::new(426_400_000, 6, 4, 0, 0),
    Frequency::new(466_500_000, 3, 3, 0, 0),
];
const FTBL_GCC_CAMSS_TFE_CPHY_RX_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(240_000_000, 1, 4, 0, 0),
    Frequency::new(341_333_333, 4, 1, 4, 9),
    Frequency::new(384_000_000, 4, 3, 0, 0),
];
const FTBL_GCC_CAMSS_TOP_AHB_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(40_000_000, 2, 14, 0, 0),
    Frequency::new(80_000_000, 1, 14, 0, 0),
];
const FTBL_GCC_CPUSS_AHB_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(50_000_000, 4, 7, 0, 0),
    Frequency::new(100_000_000, 4, 3, 0, 0),
];
const FTBL_GCC_GP1_CLK_SRC: &[Frequency] = &[
    Frequency::new(25_000_000, 2, 23, 0, 0),
    Frequency::new(50_000_000, 4, 7, 0, 0),
    Frequency::new(100_000_000, 4, 3, 0, 0),
    Frequency::new(200_000_000, 4, 1, 0, 0),
];
const FTBL_GCC_PDM2_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(60_000_000, 2, 9, 0, 0),
];
const FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC: &[Frequency] = &[
    Frequency::new(7_372_800, 2, 1, 384, 15625),
    Frequency::new(14_745_600, 2, 1, 768, 15625),
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(29_491_200, 2, 1, 1536, 15625),
    Frequency::new(32_000_000, 2, 1, 8, 75),
    Frequency::new(48_000_000, 2, 1, 4, 25),
    Frequency::new(64_000_000, 2, 1, 16, 75),
    Frequency::new(75_000_000, 2, 7, 0, 0),
    Frequency::new(80_000_000, 2, 1, 4, 15),
    Frequency::new(96_000_000, 2, 1, 8, 25),
    Frequency::new(100_000_000, 2, 5, 0, 0),
    Frequency::new(102_400_000, 2, 1, 128, 375),
    Frequency::new(112_000_000, 2, 1, 28, 75),
    Frequency::new(117_964_800, 2, 1, 6144, 15625),
    Frequency::new(120_000_000, 2, 4, 0, 0),
    Frequency::new(128_000_000, 4, 5, 0, 0),
];
const FTBL_GCC_SDCC1_APPS_CLK_SRC: &[Frequency] = &[
    Frequency::new(144_000, 0, 31, 3, 25),
    Frequency::new(400_000, 0, 23, 1, 4),
    Frequency::new(20_000_000, 2, 9, 1, 3),
    Frequency::new(25_000_000, 2, 11, 1, 2),
    Frequency::new(50_000_000, 2, 11, 0, 0),
    Frequency::new(100_000_000, 2, 5, 0, 0),
    Frequency::new(192_000_000, 4, 3, 0, 0),
    Frequency::new(384_000_000, 4, 1, 0, 0),
];
const FTBL_GCC_SDCC1_ICE_CORE_CLK_SRC: &[Frequency] = &[
    Frequency::new(75_000_000, 2, 7, 0, 0),
    Frequency::new(100_000_000, 2, 5, 0, 0),
    Frequency::new(150_000_000, 2, 3, 0, 0),
    Frequency::new(200_000_000, 1, 5, 0, 0),
    Frequency::new(300_000_000, 2, 1, 0, 0),
];
const FTBL_GCC_SDCC2_APPS_CLK_SRC: &[Frequency] = &[
    Frequency::new(400_000, 0, 23, 1, 4),
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(25_000_000, 2, 23, 0, 0),
    Frequency::new(50_000_000, 2, 11, 0, 0),
    Frequency::new(100_000_000, 2, 5, 0, 0),
    Frequency::new(202_000_000, 3, 7, 0, 0),
];
const FTBL_GCC_UFS_PHY_AXI_CLK_SRC: &[Frequency] = &[
    Frequency::new(25_000_000, 2, 23, 0, 0),
    Frequency::new(50_000_000, 4, 7, 0, 0),
    Frequency::new(100_000_000, 4, 3, 0, 0),
    Frequency::new(200_000_000, 4, 1, 0, 0),
    Frequency::new(240_000_000, 1, 4, 0, 0),
];
const FTBL_GCC_UFS_PHY_ICE_CORE_CLK_SRC: &[Frequency] = &[
    Frequency::new(37_500_000, 2, 15, 0, 0),
    Frequency::new(75_000_000, 2, 7, 0, 0),
    Frequency::new(150_000_000, 2, 3, 0, 0),
    Frequency::new(300_000_000, 2, 1, 0, 0),
];
const FTBL_GCC_UFS_PHY_PHY_AUX_CLK_SRC: &[Frequency] = &[
    Frequency::new(9_600_000, 0, 3, 0, 0),
    Frequency::new(19_200_000, 0, 1, 0, 0),
];
const FTBL_GCC_UFS_PHY_UNIPRO_CORE_CLK_SRC: &[Frequency] = &[
    Frequency::new(37_500_000, 2, 15, 0, 0),
    Frequency::new(75_000_000, 2, 7, 0, 0),
    Frequency::new(150_000_000, 2, 3, 0, 0),
];
const FTBL_GCC_USB30_PRIM_MASTER_CLK_SRC: &[Frequency] = &[
    Frequency::new(66_666_667, 2, 8, 0, 0),
    Frequency::new(133_333_333, 1, 8, 0, 0),
    Frequency::new(200_000_000, 4, 1, 0, 0),
    Frequency::new(240_000_000, 1, 4, 0, 0),
];
const FTBL_GCC_USB30_PRIM_MOCK_UTMI_CLK_SRC: &[Frequency] =
    &[Frequency::new(19_200_000, 0, 1, 0, 0)];
const FTBL_GCC_VIDEO_VENUS_CLK_SRC: &[Frequency] = &[
    Frequency::new(133_000_000, 3, 7, 0, 0),
    Frequency::new(240_000_000, 3, 4, 0, 0),
    Frequency::new(300_000_000, 3, 3, 0, 0),
    Frequency::new(384_000_000, 3, 3, 0, 0),
];
macro_rules! clock {
    ($id:ident,$limits:expr,$kind:expr) => {
        Descriptor {
            id: $id,
            name: stringify!($id),
            limits: $limits,
            kind: $kind,
        }
    };
}
/// Descriptors indexed by hardware binding.
pub static CLOCKS: [Descriptor; 195] = [
    clock!(
        GPLL0,
        VDD_0,
        Kind::Pll(Pll {
            base: 0x0,
            vote: Some(0),
            layout: Layout::Fabia,
            variable: false,
            nominal: 600_000_000,
            init: None
        })
    ),
    clock!(
        GPLL0_OUT_EVEN,
        Limits::NONE,
        Kind::Post(Post {
            parent: GPLL0,
            div: 2,
            shift: Some(8),
            width: 4
        })
    ),
    clock!(
        GPLL0_OUT_ODD,
        Limits::NONE,
        Kind::Post(Post {
            parent: GPLL0,
            div: 3,
            shift: Some(12),
            width: 4
        })
    ),
    clock!(
        GPLL10,
        VDD_1,
        Kind::Pll(Pll {
            base: 0xa000,
            vote: Some(10),
            layout: Layout::Fabia,
            variable: false,
            nominal: 1_152_000_000,
            init: Some(&GPLL10_INIT)
        })
    ),
    clock!(GPLL10_OUT_EVEN, Limits::NONE, Kind::Unused),
    clock!(
        GPLL11,
        VDD_0,
        Kind::Pll(Pll {
            base: 0xb000,
            vote: Some(11),
            layout: Layout::Fabia,
            variable: true,
            nominal: 532_000_000,
            init: Some(&GPLL11_INIT)
        })
    ),
    clock!(GPLL11_OUT_EVEN, Limits::NONE, Kind::Unused),
    clock!(GPLL11_OUT_ODD, Limits::NONE, Kind::Unused),
    clock!(
        GPLL3,
        VDD_0,
        Kind::Pll(Pll {
            base: 0x3000,
            vote: Some(3),
            layout: Layout::Fabia,
            variable: false,
            nominal: 1_066_000_000,
            init: None
        })
    ),
    clock!(
        GPLL3_OUT_EVEN,
        Limits::NONE,
        Kind::Post(Post {
            parent: GPLL3,
            div: 2,
            shift: Some(8),
            width: 4
        })
    ),
    clock!(
        GPLL4,
        VDD_0,
        Kind::Pll(Pll {
            base: 0x4000,
            vote: Some(4),
            layout: Layout::Fabia,
            variable: false,
            nominal: 806_400_000,
            init: None
        })
    ),
    clock!(GPLL4_OUT_EVEN, Limits::NONE, Kind::Unused),
    clock!(
        GPLL5,
        VDD_0,
        Kind::Pll(Pll {
            base: 0x5000,
            vote: Some(5),
            layout: Layout::Fabia,
            variable: false,
            nominal: 933_000_000,
            init: None
        })
    ),
    clock!(GPLL5_OUT_EVEN, Limits::NONE, Kind::Unused),
    clock!(
        GPLL6,
        VDD_0,
        Kind::Pll(Pll {
            base: 0x6000,
            vote: Some(6),
            layout: Layout::Fabia,
            variable: false,
            nominal: 768_000_000,
            init: None
        })
    ),
    clock!(
        GPLL6_OUT_EVEN,
        Limits::NONE,
        Kind::Post(Post {
            parent: GPLL6,
            div: 2,
            shift: Some(8),
            width: 4
        })
    ),
    clock!(
        GPLL7,
        VDD_0,
        Kind::Pll(Pll {
            base: 0x7000,
            vote: Some(7),
            layout: Layout::Fabia,
            variable: false,
            nominal: 808_000_000,
            init: None
        })
    ),
    clock!(GPLL7_OUT_EVEN, Limits::NONE, Kind::Unused),
    clock!(
        GPLL8,
        VDD_0,
        Kind::Pll(Pll {
            base: 0x8000,
            vote: Some(8),
            layout: Layout::Fabia,
            variable: true,
            nominal: 420_000_000,
            init: Some(&GPLL8_INIT)
        })
    ),
    clock!(
        GPLL8_OUT_EVEN,
        Limits::NONE,
        Kind::Post(Post {
            parent: GPLL8,
            div: 2,
            shift: Some(8),
            width: 4
        })
    ),
    clock!(
        GPLL9,
        VDD_2,
        Kind::Pll(Pll {
            base: 0x9000,
            vote: Some(9),
            layout: Layout::Agera,
            variable: true,
            nominal: 1_920_000_000,
            init: Some(&GPLL9_INIT)
        })
    ),
    clock!(
        GPLL9_OUT_MAIN,
        Limits::NONE,
        Kind::Post(Post {
            parent: GPLL9,
            div: 4,
            shift: Some(8),
            width: 2
        })
    ),
    clock!(
        GPLL9_OUT_EARLY,
        Limits::NONE,
        Kind::Post(Post {
            parent: GPLL9,
            div: 2,
            shift: None,
            width: 0
        })
    ),
    clock!(
        GCC_AHB2PHY_CSI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_d004,
            bit: 0,
            halt: 0x1_d004,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_AHB2PHY_USB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_d008,
            bit: 0,
            halt: 0x1_d008,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_BIMC_GPU_AXI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_1154,
            bit: 0,
            halt: 0x7_1154,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_BOOT_ROM_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 10,
            halt: 0x2_3004,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_CAM_THROTTLE_NRT_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 27,
            halt: 0x1_7070,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_CAM_THROTTLE_RT_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 26,
            halt: 0x1_706c,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_CAMERA_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_7008,
            bit: 0,
            halt: 0x1_7008,
            check: Halt::Delay,
            hwcg: true,
            critical: true,
            parent: None
        })
    ),
    clock!(
        GCC_CAMERA_XO_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_7028,
            bit: 0,
            halt: 0x1_7028,
            check: Halt::Poll,
            hwcg: false,
            critical: true,
            parent: None
        })
    ),
    clock!(
        GCC_CAMSS_AXI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_8044,
            bit: 0,
            halt: 0x5_8044,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_AXI_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_AXI_CLK_SRC,
        VDD_3,
        Kind::Root(Root {
            slot: 0,
            cmd: 0x5_802c,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_8,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_AXI_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_CAMNOC_ATB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_804c,
            bit: 0,
            halt: 0x5_804c,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_CAMSS_CAMNOC_NTS_XO_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_8050,
            bit: 0,
            halt: 0x5_8050,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_CAMSS_CCI_0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_6018,
            bit: 0,
            halt: 0x5_6018,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_CCI_0_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_CCI_0_CLK_SRC,
        VDD_4,
        Kind::Root(Root {
            slot: 1,
            cmd: 0x5_6000,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_9,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_CCI_0_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_CCI_1_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_c018,
            bit: 0,
            halt: 0x5_c018,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_CCI_1_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_CCI_1_CLK_SRC,
        VDD_4,
        Kind::Root(Root {
            slot: 2,
            cmd: 0x5_c000,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_9,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_CCI_0_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_CPHY_0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_2088,
            bit: 0,
            halt: 0x5_2088,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_CPHY_RX_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_CPHY_1_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_208c,
            bit: 0,
            halt: 0x5_208c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_CPHY_RX_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_CPHY_2_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_2090,
            bit: 0,
            halt: 0x5_2090,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_CPHY_RX_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_CPHY_3_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_20f8,
            bit: 0,
            halt: 0x5_20f8,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_CPHY_RX_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_CSI0PHYTIMER_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_9018,
            bit: 0,
            halt: 0x5_9018,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_CSI0PHYTIMER_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_CSI0PHYTIMER_CLK_SRC,
        VDD_5,
        Kind::Root(Root {
            slot: 3,
            cmd: 0x5_9000,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_4,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_CSI0PHYTIMER_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_CSI1PHYTIMER_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_9034,
            bit: 0,
            halt: 0x5_9034,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_CSI1PHYTIMER_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_CSI1PHYTIMER_CLK_SRC,
        VDD_5,
        Kind::Root(Root {
            slot: 4,
            cmd: 0x5_901c,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_4,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_CSI0PHYTIMER_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_CSI2PHYTIMER_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_9050,
            bit: 0,
            halt: 0x5_9050,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_CSI2PHYTIMER_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_CSI2PHYTIMER_CLK_SRC,
        VDD_5,
        Kind::Root(Root {
            slot: 5,
            cmd: 0x5_9038,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_4,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_CSI0PHYTIMER_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_MCLK0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_1018,
            bit: 0,
            halt: 0x5_1018,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_MCLK0_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_MCLK0_CLK_SRC,
        VDD_6,
        Kind::Root(Root {
            slot: 6,
            cmd: 0x5_1000,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_3,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_MCLK0_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_MCLK1_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_1034,
            bit: 0,
            halt: 0x5_1034,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_MCLK1_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_MCLK1_CLK_SRC,
        VDD_6,
        Kind::Root(Root {
            slot: 7,
            cmd: 0x5_101c,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_3,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_MCLK0_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_MCLK2_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_1050,
            bit: 0,
            halt: 0x5_1050,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_MCLK2_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_MCLK2_CLK_SRC,
        VDD_6,
        Kind::Root(Root {
            slot: 8,
            cmd: 0x5_1038,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_3,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_MCLK0_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_MCLK3_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_106c,
            bit: 0,
            halt: 0x5_106c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_MCLK3_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_MCLK3_CLK_SRC,
        VDD_6,
        Kind::Root(Root {
            slot: 9,
            cmd: 0x5_1054,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_3,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_MCLK0_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_MCLK4_CLK_SRC,
        VDD_6,
        Kind::Root(Root {
            slot: 10,
            cmd: 0x5_1070,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_3,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_MCLK0_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_NRT_AXI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_8054,
            bit: 0,
            halt: 0x5_8054,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_CAMSS_OPE_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_503c,
            bit: 0,
            halt: 0x5_503c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_OPE_AHB_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_OPE_AHB_CLK_SRC,
        VDD_7,
        Kind::Root(Root {
            slot: 11,
            cmd: 0x5_5024,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_10,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_OPE_AHB_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_OPE_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_501c,
            bit: 0,
            halt: 0x5_501c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_OPE_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_OPE_CLK_SRC,
        VDD_8,
        Kind::Root(Root {
            slot: 12,
            cmd: 0x5_5004,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: true,
            mux: MUX_10,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_OPE_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_RT_AXI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_805c,
            bit: 0,
            halt: 0x5_805c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_CAMSS_TFE_0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_201c,
            bit: 0,
            halt: 0x5_201c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_0_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_TFE_0_CLK_SRC,
        VDD_9,
        Kind::Root(Root {
            slot: 13,
            cmd: 0x5_2004,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_5,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_TFE_0_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_TFE_0_CPHY_RX_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_207c,
            bit: 0,
            halt: 0x5_207c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_CPHY_RX_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_TFE_0_CSID_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_20ac,
            bit: 0,
            halt: 0x5_20ac,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_0_CSID_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_TFE_0_CSID_CLK_SRC,
        VDD_10,
        Kind::Root(Root {
            slot: 14,
            cmd: 0x5_2094,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_6,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_TFE_0_CSID_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_TFE_1_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_203c,
            bit: 0,
            halt: 0x5_203c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_1_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_TFE_1_CLK_SRC,
        VDD_9,
        Kind::Root(Root {
            slot: 15,
            cmd: 0x5_2024,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_5,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_TFE_0_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_TFE_1_CPHY_RX_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_2080,
            bit: 0,
            halt: 0x5_2080,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_CPHY_RX_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_TFE_1_CSID_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_20cc,
            bit: 0,
            halt: 0x5_20cc,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_1_CSID_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_TFE_1_CSID_CLK_SRC,
        VDD_10,
        Kind::Root(Root {
            slot: 16,
            cmd: 0x5_20b4,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_6,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_TFE_0_CSID_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_TFE_2_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_205c,
            bit: 0,
            halt: 0x5_205c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_2_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_TFE_2_CLK_SRC,
        VDD_9,
        Kind::Root(Root {
            slot: 17,
            cmd: 0x5_2044,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_5,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_TFE_0_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_TFE_2_CPHY_RX_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_2084,
            bit: 0,
            halt: 0x5_2084,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_CPHY_RX_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_TFE_2_CSID_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_20ec,
            bit: 0,
            halt: 0x5_20ec,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TFE_2_CSID_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_TFE_2_CSID_CLK_SRC,
        VDD_10,
        Kind::Root(Root {
            slot: 18,
            cmd: 0x5_20d4,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_6,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_TFE_0_CSID_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_TFE_CPHY_RX_CLK_SRC,
        VDD_11,
        Kind::Root(Root {
            slot: 19,
            cmd: 0x5_2064,
            mnd: 16,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_11,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_TFE_CPHY_RX_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_TOP_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_8028,
            bit: 0,
            halt: 0x5_8028,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_TOP_AHB_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_TOP_AHB_CLK_SRC,
        VDD_12,
        Kind::Root(Root {
            slot: 20,
            cmd: 0x5_8010,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_8,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_TOP_AHB_CLK_SRC
        })
    ),
    clock!(
        GCC_CFG_NOC_USB3_PRIM_AXI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_a084,
            bit: 0,
            halt: 0x1_a084,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: Some(GCC_USB30_PRIM_MASTER_CLK_SRC)
        })
    ),
    clock!(
        GCC_CPUSS_AHB_CLK_SRC,
        Limits::NONE,
        Kind::Root(Root {
            slot: 21,
            cmd: 0x2_b13c,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_2_AO,
            mode: Mode::Table,
            rates: FTBL_GCC_CPUSS_AHB_CLK_SRC
        })
    ),
    clock!(
        GCC_CPUSS_AHB_POSTDIV_CLK_SRC,
        Limits::NONE,
        Kind::Divider(Divider {
            offset: 0x2_b154,
            parent: GCC_CPUSS_AHB_CLK_SRC,
            width: 4,
            read_only: true
        })
    ),
    clock!(
        GCC_CPUSS_GNOC_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 22,
            halt: 0x2_b004,
            check: Halt::Voted,
            hwcg: true,
            critical: true,
            parent: None
        })
    ),
    clock!(
        GCC_DISP_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_700c,
            bit: 0,
            halt: 0x1_700c,
            check: Halt::Voted,
            hwcg: true,
            critical: true,
            parent: None
        })
    ),
    clock!(
        GCC_DISP_GPLL0_DIV_CLK_SRC,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 20,
            halt: 0x7_9004,
            check: Halt::Delay,
            hwcg: false,
            critical: false,
            parent: Some(GCC_DISP_GPLL0_CLK_SRC)
        })
    ),
    clock!(
        GCC_DISP_HF_AXI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_7020,
            bit: 0,
            halt: 0x1_7020,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_DISP_SLEEP_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_7074,
            bit: 0,
            halt: 0x1_7074,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_DISP_THROTTLE_CORE_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 5,
            halt: 0x1_7064,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_DISP_XO_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_702c,
            bit: 0,
            halt: 0x1_702c,
            check: Halt::Voted,
            hwcg: true,
            critical: true,
            parent: None
        })
    ),
    clock!(
        GCC_GP1_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x4_d000,
            bit: 0,
            halt: 0x4_d000,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_GP1_CLK_SRC)
        })
    ),
    clock!(
        GCC_GP1_CLK_SRC,
        VDD_13,
        Kind::Root(Root {
            slot: 22,
            cmd: 0x4_d004,
            mnd: 16,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_7,
            mode: Mode::Table,
            rates: FTBL_GCC_GP1_CLK_SRC
        })
    ),
    clock!(
        GCC_GP2_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x4_e000,
            bit: 0,
            halt: 0x4_e000,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_GP2_CLK_SRC)
        })
    ),
    clock!(
        GCC_GP2_CLK_SRC,
        VDD_13,
        Kind::Root(Root {
            slot: 23,
            cmd: 0x4_e004,
            mnd: 16,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_7,
            mode: Mode::Table,
            rates: FTBL_GCC_GP1_CLK_SRC
        })
    ),
    clock!(
        GCC_GP3_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x4_f000,
            bit: 0,
            halt: 0x4_f000,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_GP3_CLK_SRC)
        })
    ),
    clock!(
        GCC_GP3_CLK_SRC,
        VDD_13,
        Kind::Root(Root {
            slot: 24,
            cmd: 0x4_f004,
            mnd: 16,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_7,
            mode: Mode::Table,
            rates: FTBL_GCC_GP1_CLK_SRC
        })
    ),
    clock!(
        GCC_GPU_CFG_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x3_6004,
            bit: 0,
            halt: 0x3_6004,
            check: Halt::Voted,
            hwcg: true,
            critical: true,
            parent: None
        })
    ),
    clock!(
        GCC_GPU_GPLL0_CLK_SRC,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 15,
            halt: 0x7_9004,
            check: Halt::Delay,
            hwcg: false,
            critical: false,
            parent: Some(GPLL0)
        })
    ),
    clock!(
        GCC_GPU_GPLL0_DIV_CLK_SRC,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 16,
            halt: 0x7_9004,
            check: Halt::Delay,
            hwcg: false,
            critical: false,
            parent: Some(GPLL0_OUT_EVEN)
        })
    ),
    clock!(
        GCC_GPU_MEMNOC_GFX_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x3_600c,
            bit: 0,
            halt: 0x3_600c,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_GPU_SNOC_DVM_GFX_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x3_6018,
            bit: 0,
            halt: 0x3_6018,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_GPU_THROTTLE_CORE_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 31,
            halt: 0x3_6048,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(GCC_GPU_THROTTLE_XO_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GCC_PDM2_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x2_000c,
            bit: 0,
            halt: 0x2_000c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_PDM2_CLK_SRC)
        })
    ),
    clock!(
        GCC_PDM2_CLK_SRC,
        VDD_14,
        Kind::Root(Root {
            slot: 25,
            cmd: 0x2_0010,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_0,
            mode: Mode::Table,
            rates: FTBL_GCC_PDM2_CLK_SRC
        })
    ),
    clock!(
        GCC_PDM_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x2_0004,
            bit: 0,
            halt: 0x2_0004,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_PDM_XO4_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x2_0008,
            bit: 0,
            halt: 0x2_0008,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_PRNG_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 13,
            halt: 0x2_1004,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QMIP_CAMERA_NRT_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 0,
            halt: 0x1_7014,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QMIP_CAMERA_RT_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 2,
            halt: 0x1_7060,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QMIP_DISP_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 1,
            halt: 0x1_7018,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QMIP_GPU_CFG_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 4,
            halt: 0x3_6040,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QMIP_VIDEO_VCODEC_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 25,
            halt: 0x1_7010,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_CORE_2X_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 9,
            halt: 0x1_f014,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_CORE_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 8,
            halt: 0x1_f00c,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 10,
            halt: 0x1_f144,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP0_S0_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S0_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 26,
            cmd: 0x1_f148,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S1_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 11,
            halt: 0x1_f274,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP0_S1_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S1_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 27,
            cmd: 0x1_f278,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S2_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 12,
            halt: 0x1_f3a4,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP0_S2_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S2_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 28,
            cmd: 0x1_f3a8,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: true,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S3_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 13,
            halt: 0x1_f4d4,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP0_S3_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S3_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 29,
            cmd: 0x1_f4d8,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S4_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 14,
            halt: 0x1_f604,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP0_S4_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S4_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 30,
            cmd: 0x1_f608,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: true,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S5_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 15,
            halt: 0x1_f734,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP0_S5_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP0_S5_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 31,
            cmd: 0x1_f738,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_CORE_2X_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 20,
            halt: 0x5_3014,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_CORE_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 19,
            halt: 0x5_300c,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 21,
            halt: 0x5_3018,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP1_S0_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S0_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 32,
            cmd: 0x5_301c,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S1_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 22,
            halt: 0x5_3148,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP1_S1_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S1_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 33,
            cmd: 0x5_314c,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S2_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 23,
            halt: 0x5_3278,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP1_S2_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S2_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 34,
            cmd: 0x5_327c,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S3_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 24,
            halt: 0x5_33a8,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP1_S3_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S3_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 35,
            cmd: 0x5_33ac,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S4_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 25,
            halt: 0x7_900c,
            check: Halt::Delay,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP1_S4_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S4_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 36,
            cmd: 0x5_34dc,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S5_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 26,
            halt: 0x5_3608,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(GCC_QUPV3_WRAP1_S5_CLK_SRC)
        })
    ),
    clock!(
        GCC_QUPV3_WRAP1_S5_CLK_SRC,
        VDD_15,
        Kind::Root(Root {
            slot: 37,
            cmd: 0x5_360c,
            mnd: 16,
            safe: true,
            dfs: true,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_QUPV3_WRAP0_S0_CLK_SRC
        })
    ),
    clock!(
        GCC_QUPV3_WRAP_0_M_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 6,
            halt: 0x1_f004,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QUPV3_WRAP_0_S_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 7,
            halt: 0x1_f008,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QUPV3_WRAP_1_M_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 17,
            halt: 0x7_900c,
            check: Halt::Delay,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_QUPV3_WRAP_1_S_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_900c,
            bit: 18,
            halt: 0x7_900c,
            check: Halt::Delay,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_SDCC1_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x3_8008,
            bit: 0,
            halt: 0x3_8008,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_SDCC1_APPS_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x3_8004,
            bit: 0,
            halt: 0x3_8004,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_SDCC1_APPS_CLK_SRC)
        })
    ),
    clock!(
        GCC_SDCC1_APPS_CLK_SRC,
        VDD_16,
        Kind::Root(Root {
            slot: 38,
            cmd: 0x3_8028,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GCC_SDCC1_APPS_CLK_SRC
        })
    ),
    clock!(
        GCC_SDCC1_ICE_CORE_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x3_800c,
            bit: 0,
            halt: 0x3_800c,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: Some(GCC_SDCC1_ICE_CORE_CLK_SRC)
        })
    ),
    clock!(
        GCC_SDCC1_ICE_CORE_CLK_SRC,
        VDD_17,
        Kind::Root(Root {
            slot: 39,
            cmd: 0x3_8010,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_0,
            mode: Mode::Table,
            rates: FTBL_GCC_SDCC1_ICE_CORE_CLK_SRC
        })
    ),
    clock!(
        GCC_SDCC2_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_e008,
            bit: 0,
            halt: 0x1_e008,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_SDCC2_APPS_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_e004,
            bit: 0,
            halt: 0x1_e004,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_SDCC2_APPS_CLK_SRC)
        })
    ),
    clock!(
        GCC_SDCC2_APPS_CLK_SRC,
        VDD_18,
        Kind::Root(Root {
            slot: 40,
            cmd: 0x1_e00c,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_12,
            mode: Mode::Table,
            rates: FTBL_GCC_SDCC2_APPS_CLK_SRC
        })
    ),
    clock!(
        GCC_SYS_NOC_CPUSS_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 0,
            halt: 0x2_b06c,
            check: Halt::Voted,
            hwcg: true,
            critical: true,
            parent: Some(GCC_CPUSS_AHB_POSTDIV_CLK_SRC)
        })
    ),
    clock!(
        GCC_SYS_NOC_UFS_PHY_AXI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x4_5098,
            bit: 0,
            halt: 0x4_5098,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_UFS_PHY_AXI_CLK_SRC)
        })
    ),
    clock!(
        GCC_SYS_NOC_USB3_PRIM_AXI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_a080,
            bit: 0,
            halt: 0x1_a080,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: Some(GCC_USB30_PRIM_MASTER_CLK_SRC)
        })
    ),
    clock!(
        GCC_UFS_PHY_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x4_5014,
            bit: 0,
            halt: 0x4_5014,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_UFS_PHY_AXI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x4_5010,
            bit: 0,
            halt: 0x4_5010,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: Some(GCC_UFS_PHY_AXI_CLK_SRC)
        })
    ),
    clock!(
        GCC_UFS_PHY_AXI_CLK_SRC,
        VDD_19,
        Kind::Root(Root {
            slot: 41,
            cmd: 0x4_5020,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_2,
            mode: Mode::Table,
            rates: FTBL_GCC_UFS_PHY_AXI_CLK_SRC
        })
    ),
    clock!(
        GCC_UFS_PHY_ICE_CORE_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x4_5044,
            bit: 0,
            halt: 0x4_5044,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: Some(GCC_UFS_PHY_ICE_CORE_CLK_SRC)
        })
    ),
    clock!(
        GCC_UFS_PHY_ICE_CORE_CLK_SRC,
        VDD_20,
        Kind::Root(Root {
            slot: 42,
            cmd: 0x4_5048,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_0,
            mode: Mode::Table,
            rates: FTBL_GCC_UFS_PHY_ICE_CORE_CLK_SRC
        })
    ),
    clock!(
        GCC_UFS_PHY_PHY_AUX_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x4_5078,
            bit: 0,
            halt: 0x4_5078,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: Some(GCC_UFS_PHY_PHY_AUX_CLK_SRC)
        })
    ),
    clock!(
        GCC_UFS_PHY_PHY_AUX_CLK_SRC,
        VDD_21,
        Kind::Root(Root {
            slot: 43,
            cmd: 0x4_507c,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_0,
            mode: Mode::Table,
            rates: FTBL_GCC_UFS_PHY_PHY_AUX_CLK_SRC
        })
    ),
    clock!(
        GCC_UFS_PHY_RX_SYMBOL_0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x4_501c,
            bit: 0,
            halt: 0x4_501c,
            check: Halt::Skip,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_UFS_PHY_TX_SYMBOL_0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x4_5018,
            bit: 0,
            halt: 0x4_5018,
            check: Halt::Skip,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_UFS_PHY_UNIPRO_CORE_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x4_5040,
            bit: 0,
            halt: 0x4_5040,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: Some(GCC_UFS_PHY_UNIPRO_CORE_CLK_SRC)
        })
    ),
    clock!(
        GCC_UFS_PHY_UNIPRO_CORE_CLK_SRC,
        VDD_22,
        Kind::Root(Root {
            slot: 44,
            cmd: 0x4_5060,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_0,
            mode: Mode::Table,
            rates: FTBL_GCC_UFS_PHY_UNIPRO_CORE_CLK_SRC
        })
    ),
    clock!(
        GCC_USB30_PRIM_MASTER_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_a010,
            bit: 0,
            halt: 0x1_a010,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_USB30_PRIM_MASTER_CLK_SRC)
        })
    ),
    clock!(
        GCC_USB30_PRIM_MASTER_CLK_SRC,
        VDD_23,
        Kind::Root(Root {
            slot: 45,
            cmd: 0x1_a01c,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_2,
            mode: Mode::Table,
            rates: FTBL_GCC_USB30_PRIM_MASTER_CLK_SRC
        })
    ),
    clock!(
        GCC_USB30_PRIM_MOCK_UTMI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_a018,
            bit: 0,
            halt: 0x1_a018,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_USB30_PRIM_MOCK_UTMI_POSTDIV_CLK_SRC)
        })
    ),
    clock!(
        GCC_USB30_PRIM_MOCK_UTMI_CLK_SRC,
        VDD_21,
        Kind::Root(Root {
            slot: 46,
            cmd: 0x1_a034,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_0,
            mode: Mode::Table,
            rates: FTBL_GCC_USB30_PRIM_MOCK_UTMI_CLK_SRC
        })
    ),
    clock!(
        GCC_USB30_PRIM_MOCK_UTMI_POSTDIV_CLK_SRC,
        Limits::NONE,
        Kind::Divider(Divider {
            offset: 0x1_a04c,
            parent: GCC_USB30_PRIM_MOCK_UTMI_CLK_SRC,
            width: 2,
            read_only: true
        })
    ),
    clock!(
        GCC_USB30_PRIM_SLEEP_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_a014,
            bit: 0,
            halt: 0x1_a014,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_USB3_PRIM_CLKREF_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x8_c010,
            bit: 0,
            halt: 0x8_c010,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_USB3_PRIM_PHY_AUX_CLK_SRC,
        VDD_21,
        Kind::Root(Root {
            slot: 47,
            cmd: 0x1_a060,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_13,
            mode: Mode::Table,
            rates: FTBL_GCC_USB30_PRIM_MOCK_UTMI_CLK_SRC
        })
    ),
    clock!(
        GCC_USB3_PRIM_PHY_COM_AUX_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_a054,
            bit: 0,
            halt: 0x1_a054,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_USB3_PRIM_PHY_AUX_CLK_SRC)
        })
    ),
    clock!(
        GCC_USB3_PRIM_PHY_PIPE_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_a058,
            bit: 0,
            halt: 0x1_a058,
            check: Halt::Skip,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_VCODEC0_AXI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x6_e008,
            bit: 0,
            halt: 0x6_e008,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_VENUS_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x6_e010,
            bit: 0,
            halt: 0x6_e010,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_VENUS_CTL_AXI_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x6_e004,
            bit: 0,
            halt: 0x6_e004,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_VIDEO_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_7004,
            bit: 0,
            halt: 0x1_7004,
            check: Halt::Delay,
            hwcg: true,
            critical: true,
            parent: None
        })
    ),
    clock!(
        GCC_VIDEO_AXI0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_701c,
            bit: 0,
            halt: 0x1_701c,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_VIDEO_THROTTLE_CORE_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x7_9004,
            bit: 28,
            halt: 0x1_7068,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_VIDEO_VCODEC0_SYS_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_80a4,
            bit: 0,
            halt: 0x5_80a4,
            check: Halt::Voted,
            hwcg: true,
            critical: false,
            parent: Some(GCC_VIDEO_VENUS_CLK_SRC)
        })
    ),
    clock!(
        GCC_VIDEO_VENUS_CLK_SRC,
        VDD_24,
        Kind::Root(Root {
            slot: 48,
            cmd: 0x5_8060,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: true,
            mux: MUX_14,
            mode: Mode::Table,
            rates: FTBL_GCC_VIDEO_VENUS_CLK_SRC
        })
    ),
    clock!(
        GCC_VIDEO_VENUS_CTL_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_808c,
            bit: 0,
            halt: 0x5_808c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_VIDEO_VENUS_CLK_SRC)
        })
    ),
    clock!(
        GCC_VIDEO_XO_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1_7024,
            bit: 0,
            halt: 0x1_7024,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_UFS_MEM_CLKREF_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x8_c000,
            bit: 0,
            halt: 0x8_c000,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_RX5_PCIE_CLKREF_EN_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x8_c00c,
            bit: 0,
            halt: 0x8_c00c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GCC_DISP_GPLL0_CLK_SRC,
        Limits::NONE,
        Kind::Divider(Divider {
            offset: 0x1_7058,
            parent: GPLL0,
            width: 2,
            read_only: false
        })
    ),
    clock!(
        GCC_CAMSS_CSI3PHYTIMER_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_906c,
            bit: 0,
            halt: 0x5_906c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_CSI3PHYTIMER_CLK_SRC)
        })
    ),
    clock!(
        GCC_CAMSS_CSI3PHYTIMER_CLK_SRC,
        VDD_5,
        Kind::Root(Root {
            slot: 49,
            cmd: 0x5_9054,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_4,
            mode: Mode::Table,
            rates: FTBL_GCC_CAMSS_CSI0PHYTIMER_CLK_SRC
        })
    ),
    clock!(
        GCC_CAMSS_MCLK4_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5_1088,
            bit: 0,
            halt: 0x5_1088,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GCC_CAMSS_MCLK4_CLK_SRC)
        })
    ),
];
