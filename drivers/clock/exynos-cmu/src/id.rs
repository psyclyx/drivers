// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2022 Samsung Electronics Co., Ltd.
// Derived from dt-bindings/clock/zuma.h, clk/gs/clk-zuma.c and
// cal-if/zuma/cmucal-{qch,sfr}.c.
//! Typed clock identities. Twelve pairs share a firmware number. Use
//! the published name or iterate all candidates for such a number.
use crate::{
    Clock, Cmu, graph as g,
    tree::{Address, Description, Output},
};

macro_rules! clocks {
    ($($name:ident, $index:literal, $id:literal, $output:expr;)+) => {
        $(#[doc=concat!(stringify!($name), ", binding ", stringify!($id), ".")]
        pub const $name:Clock=Clock($index);)+
        /// All clocks in binding order, including aliased numbers.
        pub const ALL: &[Clock] = &[$($name),+];
        pub(crate) static DESCRIPTIONS: &[Description] = &[$(Description {name:stringify!($name),id:$id,output:$output}),+];
    };
}

clocks! {
    OSCCLK, 0, 1, Output::Auto(&g::OSC);
    MUX_APM_FUNCSRC, 1, 10, Output::Auto(&g::MUX_CLKCMU_APM_FUNCSRC);
    MUX_APM_FUNC, 2, 11, Output::Auto(&g::MUX_CLKCMU_APM_FUNC);
    DOUT_CLK_APM_BOOST, 3, 14, Output::Divide(&g::DIV_CLK_APM_BOOST);
    DOUT_CLK_APM_USI0_UART, 4, 15, Output::Divide(&g::DIV_CLK_APM_USI0_UART);
    DOUT_CLK_APM_USI1_UART, 5, 16, Output::Divide(&g::DIV_CLK_APM_USI1_UART);
    DOUT_CLK_APM_USI0_USI, 6, 17, Output::Divide(&g::DIV_CLK_APM_USI0_USI);
    GATE_DFTMUX_CMU_CIS_CLK0, 7, 50, Output::Qch(Address::new(Cmu::Top, 0x3004), None, true);
    GATE_DFTMUX_CMU_CIS_CLK1, 8, 51, Output::Qch(Address::new(Cmu::Top, 0x3008), None, true);
    GATE_DFTMUX_CMU_CIS_CLK2, 9, 52, Output::Qch(Address::new(Cmu::Top, 0x300c), None, true);
    GATE_DFTMUX_CMU_CIS_CLK3, 10, 53, Output::Qch(Address::new(Cmu::Top, 0x3010), None, true);
    GATE_DFTMUX_CMU_CIS_CLK4, 11, 54, Output::Qch(Address::new(Cmu::Top, 0x3014), None, true);
    GATE_DFTMUX_CMU_CIS_CLK5, 12, 55, Output::Qch(Address::new(Cmu::Top, 0x3018), None, true);
    GATE_DFTMUX_CMU_CIS_CLK6, 13, 56, Output::Qch(Address::new(Cmu::Top, 0x301c), None, true);
    GATE_DFTMUX_CMU_CIS_CLK7, 14, 57, Output::Qch(Address::new(Cmu::Top, 0x3020), None, true);
    CIS_CLK0, 15, 59, Output::Divide(&g::CLKCMU_CIS_CLK0);
    CIS_CLK1, 16, 60, Output::Divide(&g::CLKCMU_CIS_CLK1);
    CIS_CLK2, 17, 61, Output::Divide(&g::CLKCMU_CIS_CLK2);
    CIS_CLK3, 18, 62, Output::Divide(&g::CLKCMU_CIS_CLK3);
    CIS_CLK4, 19, 63, Output::Divide(&g::CLKCMU_CIS_CLK4);
    CIS_CLK5, 20, 64, Output::Divide(&g::CLKCMU_CIS_CLK5);
    CIS_CLK6, 21, 65, Output::Divide(&g::CLKCMU_CIS_CLK6);
    CIS_CLK7, 22, 66, Output::Divide(&g::CLKCMU_CIS_CLK7);
    VDOUT_CLK_TOP_HSI0_NOC, 23, 67, Output::Divide(&g::CLKCMU_HSI0_NOC);
    UMUX_CLKCMU_NOCL1B_NOC, 24, 100, Output::Auto(&g::MUX_CLKCMU_NOCL1B_NOC_USER);
    MUX_NOCL1B_NOC_OPTION1, 25, 101, Output::Auto(&g::MUX_CLK_NOCL1B_NOC_OPTION1);
    DOUT_CLK_NOCL1B_NOCP, 26, 102, Output::Divide(&g::DIV_CLK_NOCL1B_NOCP);
    UMUX_CLKCMU_NOCL2AA_NOC, 27, 150, Output::Auto(&g::MUX_CLKCMU_NOCL2AA_NOC_USER);
    UMUX_CLKCMU_NOCL2AB_NOC, 28, 150, Output::Auto(&g::MUX_CLKCMU_NOCL2AB_NOC_USER);
    DOUT_CLK_NOCL2AA_NOCP, 29, 151, Output::Divide(&g::DIV_CLK_NOCL2AA_NOCP);
    DOUT_CLK_NOCL2AB_NOCP, 30, 151, Output::Divide(&g::DIV_CLK_NOCL2AB_NOCP);
    UMUX_CLKCMU_NOCL1A_NOC, 31, 200, Output::Auto(&g::MUX_CLKCMU_NOCL1A_NOC_USER);
    DOUT_CLK_NOCL1A_NOCP, 32, 201, Output::Divide(&g::DIV_CLK_NOCL1A_NOCP);
    UMUX_CLKCMU_NOCL0_NOC, 33, 250, Output::Auto(&g::MUX_CLKCMU_NOCL0_NOC_USER);
    UMUX_CLKCMU_EH_NOC, 34, 300, Output::Auto(&g::MUX_CLKCMU_EH_NOC_USER);
    DOUT_CLK_EH_NOCP, 35, 301, Output::Divide(&g::DIV_CLK_EH_NOCP);
    GATE_GPU, 36, 350, Output::Qch(Address::new(Cmu::G3d, 0x3044), None, false);
    UMUX_CLKCMU_DPUF0_NOC, 37, 400, Output::Auto(&g::MUX_CLKCMU_DPUF0_NOC_USER);
    UMUX_CLKCMU_DPUF1_NOC, 38, 401, Output::Auto(&g::MUX_CLKCMU_DPUF1_NOC_USER);
    DOUT_CLK_DPUF0_NOCP, 39, 402, Output::Divide(&g::DIV_CLK_DPUF0_NOCP);
    DOUT_CLK_DPUF1_NOCP, 40, 403, Output::Divide(&g::DIV_CLK_DPUF1_NOCP);
    UMUX_CLKCMU_DPUB_NOC, 41, 450, Output::Auto(&g::MUX_CLKCMU_DPUB_NOC_USER);
    GATE_DPUB, 42, 451, Output::Qch(Address::new(Cmu::Dpub, 0x3064), Some(UMUX_CLKCMU_DPUB_NOC), false);
    DOUT_CLK_DPUB_NOCP, 43, 452, Output::Divide(&g::DIV_CLK_DPUB_NOCP);
    UMUX_CLKCMU_G2D_G2D, 44, 500, Output::Auto(&g::MUX_CLKCMU_G2D_G2D_USER);
    UMUX_CLKCMU_G2D_JPEG, 45, 501, Output::Auto(&g::MUX_CLKCMU_G2D_JPEG_USER);
    GATE_G2D, 46, 502, Output::Qch(Address::new(Cmu::G2d, 0x3038), Some(UMUX_CLKCMU_G2D_G2D), false);
    GATE_JPEG, 47, 503, Output::Qch(Address::new(Cmu::G2d, 0x3040), Some(UMUX_CLKCMU_G2D_JPEG), false);
    DOUT_CLK_G2D_NOCP, 48, 504, Output::Divide(&g::DIV_CLK_G2D_NOCP);
    UMUX_CLKCMU_HSI0_TCXO, 49, 550, Output::Auto(&g::MUX_CLKCMU_HSI0_TCXO_USER);
    MUX_HSI0_USB20_REF, 50, 551, Output::Select(&g::MUX_CLK_HSI0_USB20_REF);
    UMUX_CLKCMU_HSI0_USB32DRD, 51, 552, Output::Auto(&g::MUX_CLKCMU_HSI0_USB32DRD_USER);
    UMUX_CLKCMU_HSI0_USB20, 52, 553, Output::Auto(&g::MUX_CLKCMU_HSI0_USB20_USER);
    MUX_HSI0_USB32DRD, 53, 554, Output::Auto(&g::MUX_CLK_HSI0_USB32DRD);
    UMUX_CLKCMU_HSI0_NOC, 54, 555, Output::Auto(&g::MUX_CLKCMU_HSI0_NOC_USER);
    UMUX_CLKCMU_HSI0_ALT, 55, 556, Output::Auto(&g::MUX_CLKCMU_HSI0_ALT_USER);
    MUX_HSI0_NOC, 56, 557, Output::Auto(&g::MUX_CLK_HSI0_NOC);
    UMUX_CLKCMU_HSI0_DPGTC, 57, 558, Output::Auto(&g::MUX_CLKCMU_HSI0_DPGTC_USER);
    GATE_USB32DRD_LINK, 58, 559, Output::Qch(Address::new(Cmu::Hsi0, 0x30c0), Some(MUX_HSI0_USB32DRD), false);
    DOUT_CLK_HSI0_USB32DRD, 59, 560, Output::Divide(&g::DIV_CLK_HSI0_USB32DRD);
    GATE_HSI0_USI0_USI, 60, 561, Output::Qch(Address::new(Cmu::Hsi0, 0x30c4), None, false);
    GATE_HSI0_USI1_USI, 61, 562, Output::Qch(Address::new(Cmu::Hsi0, 0x30c8), None, false);
    GATE_HSI0_USI2_USI, 62, 563, Output::Qch(Address::new(Cmu::Hsi0, 0x30cc), None, false);
    GATE_HSI0_USI3_USI, 63, 564, Output::Qch(Address::new(Cmu::Hsi0, 0x30d0), None, false);
    GATE_HSI0_USI4_USI, 64, 565, Output::Qch(Address::new(Cmu::Hsi0, 0x30d4), None, false);
    VDOUT_CLK_HSI0_USI0_USI, 65, 566, Output::Serial(&g::DIV_CLK_HSI0_USI0, g::HSI_USI);
    VDOUT_CLK_HSI0_USI1_USI, 66, 567, Output::Serial(&g::DIV_CLK_HSI0_USI1, g::HSI_USI);
    VDOUT_CLK_HSI0_USI2_USI, 67, 568, Output::Serial(&g::DIV_CLK_HSI0_USI2, g::HSI_USI);
    VDOUT_CLK_HSI0_USI3_USI, 68, 569, Output::Serial(&g::DIV_CLK_HSI0_USI3, g::HSI_USI);
    VDOUT_CLK_HSI0_USI4_USI, 69, 570, Output::Serial(&g::DIV_CLK_HSI0_USI4, g::HSI_USI);
    UMUX_CLKCMU_HSI0_DPOSC_USER, 70, 571, Output::User(&g::MUX_CLKCMU_HSI0_DPOSC_USER);
    UMUX_CLKCMU_HSI1_NOC, 71, 600, Output::Auto(&g::MUX_CLKCMU_HSI1_NOC_USER);
    UMUX_CLKCMU_HSI1_PCIE, 72, 601, Output::Auto(&g::MUX_CLKCMU_HSI1_PCIE_USER);
    GATE_PCIE_GEN3_0_UDBG, 73, 602, Output::Qch(Address::new(Cmu::Hsi1, 0x3084), Some(UMUX_CLKCMU_HSI1_NOC), false);
    GATE_PCIE_GEN3_0_AXI, 74, 603, Output::Qch(Address::new(Cmu::Hsi1, 0x306c), Some(UMUX_CLKCMU_HSI1_NOC), false);
    GATE_PCIE_GEN3_0_APB, 75, 604, Output::Qch(Address::new(Cmu::Hsi1, 0x3064), Some(UMUX_CLKCMU_HSI1_NOC), false);
    GATE_PCIE_GEN3_0_PCS_APB, 76, 606, Output::Qch(Address::new(Cmu::Hsi1, 0x307c), Some(UMUX_CLKCMU_HSI1_NOC), false);
    GATE_PCIE_GEN3_0_PMA_APB, 77, 607, Output::Qch(Address::new(Cmu::Hsi1, 0x3080), Some(UMUX_CLKCMU_HSI1_NOC), false);
    UMUX_CLKCMU_HSI2_NOC, 78, 650, Output::Auto(&g::MUX_CLKCMU_HSI2_NOC_USER);
    UMUX_CLKCMU_HSI2_PCIE, 79, 651, Output::Auto(&g::MUX_CLKCMU_HSI2_PCIE_USER);
    UMUX_CLKCMU_HSI2_UFS_EMBD, 80, 652, Output::Auto(&g::MUX_CLKCMU_HSI2_UFS_EMBD_USER);
    UMUX_CLKCMU_HSI2_MMC_CARD, 81, 653, Output::Auto(&g::MUX_CLKCMU_HSI2_MMC_CARD_USER);
    GATE_MMC_CARD, 82, 654, Output::Qch(Address::new(Cmu::Hsi2, 0x3050), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_PCIE_GEN3A_1_AXI, 83, 655, Output::Qch(Address::new(Cmu::Hsi2, 0x3060), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_PCIE_GEN3B_1_AXI, 84, 655, Output::Qch(Address::new(Cmu::Hsi2, 0x305c), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_PCIE_GEN3A_1_APB, 85, 656, Output::Qch(Address::new(Cmu::Hsi2, 0x3058), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_PCIE_GEN3B_1_APB, 86, 656, Output::Qch(Address::new(Cmu::Hsi2, 0x3054), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_PCIE_GEN3A_1_DBG, 87, 657, Output::Qch(Address::new(Cmu::Hsi2, 0x3068), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_PCIE_GEN3B_1_DBG, 88, 657, Output::Qch(Address::new(Cmu::Hsi2, 0x30d0), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_PCIE_GEN3A_1_PCS_APB, 89, 659, Output::Qch(Address::new(Cmu::Hsi2, 0x306c), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_PCIE_GEN3B_1_PCS_APB, 90, 659, Output::Qch(Address::new(Cmu::Hsi2, 0x30a8), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_PCIE_GEN3A_1_PMA_APB, 91, 660, Output::Qch(Address::new(Cmu::Hsi2, 0x3070), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_PCIE_GEN3B_1_PMA_APB, 92, 660, Output::Qch(Address::new(Cmu::Hsi2, 0x30cc), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_UFS_EMBD, 93, 665, Output::Qch(Address::new(Cmu::Hsi2, 0x30c4), Some(UMUX_CLKCMU_HSI2_NOC), false);
    GATE_UFS_EMBD_FMP, 94, 666, Output::Qch(Address::new(Cmu::Hsi2, 0x30c8), Some(UMUX_CLKCMU_HSI2_NOC), false);
    DOUT_CLKCMU_HSI2_MMC_CARD, 95, 667, Output::Divide(&g::CLKCMU_HSI2_MMC_CARD);
    UFS_EMBD, 96, 668, Output::Divide(&g::CLKCMU_HSI2_UFS_EMBD);
    UMUX_CLKCMU_ISPFE, 97, 700, Output::Auto(&g::MUX_CLKCMU_ISPFE_NOC_USER);
    DOUT_CLK_ISPFE_NOCP, 98, 701, Output::Divide(&g::DIV_CLK_ISPFE_NOCP);
    UMUX_CLKCMU_YUVP, 99, 750, Output::Auto(&g::MUX_CLKCMU_YUVP_NOC_USER);
    DOUT_CLK_YUVP_NOCP, 100, 751, Output::Divide(&g::DIV_CLK_YUVP_NOCP);
    UMUX_CLKCMU_RGBP_RGBP, 101, 800, Output::Auto(&g::MUX_CLKCMU_RGBP_RGBP_USER);
    UMUX_CLKCMU_GSE, 102, 800, Output::Auto(&g::MUX_CLKCMU_GSE_NOC_USER);
    UMUX_CLKCMU_RGBP_MCFP, 103, 801, Output::Auto(&g::MUX_CLKCMU_RGBP_MCFP_USER);
    DOUT_CLK_GSE_NOCP, 104, 801, Output::Divide(&g::DIV_CLK_GSE_NOCP);
    DOUT_CLK_RGBP_NOCP, 105, 802, Output::Divide(&g::DIV_CLK_RGBP_NOCP);
    UMUX_CLKCMU_MCSC, 106, 1050, Output::Auto(&g::MUX_CLKCMU_MCSC_NOC_USER);
    DOUT_CLK_MCSC_NOCP, 107, 1051, Output::Divide(&g::DIV_CLK_MCSC_NOCP);
    UMUX_CLKCMU_TNR_MERGE, 108, 1100, Output::Auto(&g::MUX_CLKCMU_TNR_MERGE_USER);
    UMUX_CLKCMU_GDC_LME, 109, 1100, Output::Auto(&g::MUX_CLKCMU_GDC_LME_USER);
    UMUX_CLKCMU_TNR_ALIGN, 110, 1101, Output::Auto(&g::MUX_CLKCMU_TNR_ALIGN_USER);
    UMUX_CLKCMU_GDC_GDC0, 111, 1101, Output::Auto(&g::MUX_CLKCMU_GDC_GDC0_USER);
    UMUX_CLKCMU_GDC_GDC1, 112, 1102, Output::Auto(&g::MUX_CLKCMU_GDC_GDC1_USER);
    DOUT_CLK_TNR_NOCP, 113, 1102, Output::Divide(&g::DIV_CLK_TNR_NOCP);
    DOUT_CLK_GDC_NOCP, 114, 1103, Output::Divide(&g::DIV_CLK_GDC_NOCP);
    UMUX_CLKCMU_MFC_MFC, 115, 1150, Output::User(&g::MUX_CLKCMU_MFC_MFC_USER);
    DOUT_CLK_MFC_NOCP, 116, 1151, Output::Divide(&g::DIV_CLK_MFC_NOCP);
    GATE_MFC, 117, 1152, Output::Qch(Address::new(Cmu::Mfc, 0x3020), Some(UMUX_CLKCMU_MFC_MFC), false);
    UMUX_MIF_DDRPHY2X, 118, 1200, Output::Auto(&g::CLKMUX_MIF_DDRPHY2X);
    UMUX_CLKCMU_MISC_NOC, 119, 1250, Output::Auto(&g::MUX_CLKCMU_MISC_NOC_USER);
    UMUX_CLKCMU_MISC_SC, 120, 1251, Output::Auto(&g::MUX_CLKCMU_MISC_SC_USER);
    GATE_MCT, 121, 1252, Output::Qch(Address::new(Cmu::Misc, 0x3084), Some(DOUT_CLK_MISC_NOCP), false);
    GATE_WDT_CL0, 122, 1253, Output::Qch(Address::new(Cmu::Misc, 0x3110), Some(DOUT_CLK_MISC_NOCP), false);
    GATE_WDT_CL1, 123, 1254, Output::Qch(Address::new(Cmu::Misc, 0x3114), Some(DOUT_CLK_MISC_NOCP), false);
    GATE_PDMA0, 124, 1255, Output::Qch(Address::new(Cmu::Misc, 0x30a0), Some(DOUT_CLK_MISC_NOCP), false);
    GATE_PDMA1, 125, 1256, Output::Qch(Address::new(Cmu::Misc, 0x30a4), Some(DOUT_CLK_MISC_NOCP), false);
    DOUT_CLK_MISC_NOCP, 126, 1257, Output::Divide(&g::DIV_CLK_MISC_NOCP);
    ATCLK, 127, 1258, Output::Qactive(Address::new(Cmu::EtrSfr, crate::regs::QACTIVE.offset), DOUT_CLK_MISC_NOCP);
    UMUX_CLKCMU_PERIC0_NOC, 128, 1300, Output::Auto(&g::MUX_CLKCMU_PERIC0_NOC_USER);
    UMUX_CLKCMU_PERIC0_USI0_UART, 129, 1301, Output::Auto(&g::MUX_CLKCMU_PERIC0_USI0_UART_USER);
    GATE_PERIC0_TOP0_USI1_USI, 130, 1302, Output::Qch(Address::new(Cmu::Peric0, 0x3074), Some(UMUX_CLKCMU_PERIC0_NOC), false);
    GATE_PERIC0_TOP0_USI2_USI, 131, 1303, Output::Qch(Address::new(Cmu::Peric0, 0x3078), Some(UMUX_CLKCMU_PERIC0_NOC), false);
    GATE_PERIC0_TOP0_USI3_USI, 132, 1304, Output::Qch(Address::new(Cmu::Peric0, 0x307c), Some(UMUX_CLKCMU_PERIC0_NOC), false);
    GATE_PERIC0_TOP0_USI4_USI, 133, 1305, Output::Qch(Address::new(Cmu::Peric0, 0x3080), Some(UMUX_CLKCMU_PERIC0_NOC), false);
    GATE_PERIC0_TOP0_USI5_USI, 134, 1306, Output::Qch(Address::new(Cmu::Peric0, 0x3084), Some(UMUX_CLKCMU_PERIC0_NOC), false);
    GATE_PERIC0_TOP0_USI6_USI, 135, 1307, Output::Qch(Address::new(Cmu::Peric0, 0x3088), Some(UMUX_CLKCMU_PERIC0_NOC), false);
    GATE_PERIC0_TOP0_USI14_USI, 136, 1308, Output::Qch(Address::new(Cmu::Peric0, 0x3070), Some(UMUX_CLKCMU_PERIC0_NOC), false);
    GATE_PERIC0_TOP1_USI0_UART, 137, 1326, Output::Qch(Address::new(Cmu::Peric0, 0x306c), None, false);
    VDOUT_CLK_PERIC0_USI0_UART, 138, 1328, Output::Serial(&g::DIV_CLK_PERIC0_USI0_UART, g::PERIC_UART);
    VDOUT_CLK_PERIC0_USI1_USI, 139, 1329, Output::Serial(&g::DIV_CLK_PERIC0_USI1_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC0_USI2_USI, 140, 1330, Output::Serial(&g::DIV_CLK_PERIC0_USI2_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC0_USI3_USI, 141, 1331, Output::Serial(&g::DIV_CLK_PERIC0_USI3_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC0_USI4_USI, 142, 1332, Output::Serial(&g::DIV_CLK_PERIC0_USI4_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC0_USI5_USI, 143, 1333, Output::Serial(&g::DIV_CLK_PERIC0_USI5_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC0_USI6_USI, 144, 1334, Output::Serial(&g::DIV_CLK_PERIC0_USI6_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC0_USI14_USI, 145, 1337, Output::Serial(&g::DIV_CLK_PERIC0_USI14_USI, g::PERIC_USI);
    UMUX_CLKCMU_PERIC1_NOC, 146, 1400, Output::Auto(&g::MUX_CLKCMU_PERIC1_NOC_USER);
    GATE_PERIC1_TOP0_USI0_USI, 147, 1401, Output::Qch(Address::new(Cmu::Peric1, 0x3038), Some(UMUX_CLKCMU_PERIC1_NOC), false);
    GATE_PERIC1_TOP0_USI9_USI, 148, 1402, Output::Qch(Address::new(Cmu::Peric1, 0x3054), Some(UMUX_CLKCMU_PERIC1_NOC), false);
    GATE_PERIC1_TOP0_USI10_USI, 149, 1403, Output::Qch(Address::new(Cmu::Peric1, 0x303c), Some(UMUX_CLKCMU_PERIC1_NOC), false);
    GATE_PERIC1_TOP0_USI11_USI, 150, 1404, Output::Qch(Address::new(Cmu::Peric1, 0x3040), Some(UMUX_CLKCMU_PERIC1_NOC), false);
    GATE_PERIC1_TOP0_USI12_USI, 151, 1405, Output::Qch(Address::new(Cmu::Peric1, 0x3044), Some(UMUX_CLKCMU_PERIC1_NOC), false);
    GATE_PERIC1_TOP0_USI13_USI, 152, 1406, Output::Qch(Address::new(Cmu::Peric1, 0x3048), Some(UMUX_CLKCMU_PERIC1_NOC), false);
    GATE_PERIC1_TOP0_USI15_USI, 153, 1407, Output::Qch(Address::new(Cmu::Peric1, 0x304c), Some(UMUX_CLKCMU_PERIC1_NOC), false);
    GATE_PERIC1_TOP0_PWM, 154, 1408, Output::Qch(Address::new(Cmu::Peric1, 0x302c), Some(UMUX_CLKCMU_PERIC1_NOC), false);
    VDOUT_CLK_PERIC1_USI0_USI, 155, 1410, Output::Serial(&g::DIV_CLK_PERIC1_USI0_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC1_USI9_USI, 156, 1411, Output::Serial(&g::DIV_CLK_PERIC1_USI9_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC1_USI10_USI, 157, 1412, Output::Serial(&g::DIV_CLK_PERIC1_USI10_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC1_USI11_USI, 158, 1413, Output::Serial(&g::DIV_CLK_PERIC1_USI11_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC1_USI12_USI, 159, 1414, Output::Serial(&g::DIV_CLK_PERIC1_USI12_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC1_USI13_USI, 160, 1415, Output::Serial(&g::DIV_CLK_PERIC1_USI13_USI, g::PERIC_USI);
    VDOUT_CLK_PERIC1_USI15_USI, 161, 1416, Output::Serial(&g::DIV_CLK_PERIC1_USI15_USI, g::PERIC_USI);
    UMUX_CLKCMU_TPU_TPU, 162, 1450, Output::Auto(&g::MUX_CLKCMU_TPU_TPU_USER);
    UMUX_CLKCMU_TPU_TPUCTL, 163, 1451, Output::Auto(&g::MUX_CLKCMU_TPU_TPUCTL_USER);
    UMUX_CLKCMU_TPU_NOC, 164, 1452, Output::Auto(&g::MUX_CLKCMU_TPU_NOC_USER);
    MUX_TPU_TPU, 165, 1454, Output::Auto(&g::MUX_CLK_TPU_TPU);
    MUX_TPU_TPUCTL, 166, 1455, Output::Auto(&g::MUX_CLK_TPU_TPUCTL);
    DOUT_CLK_TPU_TPU, 167, 1456, Output::Auto(&g::MUX_CLK_TPU_TPU);
    DOUT_CLK_TPU_TPUCTL, 168, 1457, Output::Auto(&g::MUX_CLK_TPU_TPUCTL);
    DOUT_CLK_TPU_NOCP, 169, 1458, Output::Divide(&g::DIV_CLK_TPU_NOCP);
    UMUX_CLKCMU_BW_NOC, 170, 1500, Output::Auto(&g::MUX_CLKCMU_BW_NOC_USER);
    DOUT_CLK_BW_NOCP, 171, 1501, Output::Divide(&g::DIV_CLK_BW_NOCP);
    CLKOUT1, 172, 1550, Output::Pad(1);
    CLKOUT0, 173, 1551, Output::Pad(0);
}
