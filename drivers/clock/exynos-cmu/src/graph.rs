// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2022 Samsung Electronics Co., Ltd.
// Derived from cal-if/zuma/cmucal-{node,sfr,vclk,vclklut}.c.
//! The rate paths reachable from the published clocks. Hardware gates
//! pass their source frequency through unchanged. EMPTY_CAL_ID muxes
//! select parent zero and empty dividers divide by one, as in ra.c.
use crate::{
    Cmu,
    tree::{Source, Step},
};

pub(super) static OSC: Source = Source::Osc;
pub(super) static CLKCMU_BW_NOC: Source = Source::div(Cmu::Top, 0x180c, 4, &MUX_CLKCMU_BW_NOC);
pub(super) static CLKCMU_CIS_CLK0: Source = Source::div(Cmu::Top, 0x1810, 5, &MUX_CLKCMU_CIS_CLK0);
pub(super) static CLKCMU_CIS_CLK1: Source = Source::div(Cmu::Top, 0x1814, 5, &MUX_CLKCMU_CIS_CLK1);
pub(super) static CLKCMU_CIS_CLK2: Source = Source::div(Cmu::Top, 0x1818, 5, &MUX_CLKCMU_CIS_CLK2);
pub(super) static CLKCMU_CIS_CLK3: Source = Source::div(Cmu::Top, 0x181c, 5, &MUX_CLKCMU_CIS_CLK3);
pub(super) static CLKCMU_CIS_CLK4: Source = Source::div(Cmu::Top, 0x1820, 5, &MUX_CLKCMU_CIS_CLK4);
pub(super) static CLKCMU_CIS_CLK5: Source = Source::div(Cmu::Top, 0x1824, 5, &MUX_CLKCMU_CIS_CLK5);
pub(super) static CLKCMU_CIS_CLK6: Source = Source::div(Cmu::Top, 0x1828, 5, &MUX_CLKCMU_CIS_CLK6);
pub(super) static CLKCMU_CIS_CLK7: Source = Source::div(Cmu::Top, 0x182c, 5, &MUX_CLKCMU_CIS_CLK7);
pub(super) static CLKCMU_DPUB_NOC: Source = Source::div(Cmu::Top, 0x184c, 4, &MUX_CLKCMU_DPUB_NOC);
pub(super) static CLKCMU_DPUF0_NOC: Source =
    Source::div(Cmu::Top, 0x1850, 4, &MUX_CLKCMU_DPUF0_NOC);
pub(super) static CLKCMU_DPUF1_NOC: Source =
    Source::div(Cmu::Top, 0x1854, 4, &MUX_CLKCMU_DPUF1_NOC);
pub(super) static CLKCMU_EH_NOC: Source = Source::div(Cmu::Top, 0x1858, 4, &MUX_CLKCMU_EH_NOC);
pub(super) static CLKCMU_G2D_G2D: Source = Source::div(Cmu::Top, 0x185c, 4, &MUX_CLKCMU_G2D_G2D);
pub(super) static CLKCMU_G2D_JPEG: Source = Source::div(Cmu::Top, 0x1860, 4, &MUX_CLKCMU_G2D_JPEG);
pub(super) static CLKCMU_GDC_GDC0: Source = Source::div(Cmu::Top, 0x1874, 4, &MUX_CLKCMU_GDC_GDC0);
pub(super) static CLKCMU_GDC_GDC1: Source = Source::div(Cmu::Top, 0x1878, 4, &MUX_CLKCMU_GDC_GDC1);
pub(super) static CLKCMU_GDC_LME: Source = Source::div(Cmu::Top, 0x187c, 4, &MUX_CLKCMU_GDC_LME);
pub(super) static CLKCMU_GSE_NOC: Source = Source::div(Cmu::Top, 0x1880, 4, &MUX_CLKCMU_GSE_NOC);
pub(super) static CLKCMU_HSI0_DPGTC: Source =
    Source::div(Cmu::Top, 0x1884, 4, &MUX_CLKCMU_HSI0_DPGTC);
pub(super) static CLKCMU_HSI0_DPOSC: Source =
    Source::div(Cmu::Top, 0x1888, 5, &MUX_CLKCMU_HSI0_DPOSC);
pub(super) static CLKCMU_HSI0_NOC: Source = Source::div(Cmu::Top, 0x188c, 4, &MUX_CLKCMU_HSI0_NOC);
pub(super) static CLKCMU_HSI0_PERI: Source =
    Source::div(Cmu::Top, 0x1890, 4, &MUX_CLKCMU_HSI0_PERI);
pub(super) static CLKCMU_HSI0_USB32DRD: Source =
    Source::div(Cmu::Top, 0x1894, 5, &MUX_CLKCMU_HSI0_USB32DRD);
pub(super) static CLKCMU_HSI1_NOC: Source = Source::div(Cmu::Top, 0x189c, 4, &MUX_CLKCMU_HSI1_NOC);
pub(super) static CLKCMU_HSI1_PCIE: Source =
    Source::div(Cmu::Top, 0x18a0, 3, &MUX_CLKCMU_HSI1_PCIE);
pub(super) static CLKCMU_HSI2_MMC_CARD: Source =
    Source::div(Cmu::Top, 0x18a4, 9, &MUX_CLKCMU_HSI2_MMC_CARD);
pub(super) static CLKCMU_HSI2_NOC: Source = Source::div(Cmu::Top, 0x18a8, 4, &MUX_CLKCMU_HSI2_NOC);
pub(super) static CLKCMU_HSI2_PCIE: Source =
    Source::div(Cmu::Top, 0x18ac, 3, &MUX_CLKCMU_HSI2_PCIE);
pub(super) static CLKCMU_HSI2_UFS_EMBD: Source =
    Source::div(Cmu::Top, 0x18b0, 4, &MUX_CLKCMU_HSI2_UFS_EMBD);
pub(super) static CLKCMU_ISPFE_NOC: Source =
    Source::div(Cmu::Top, 0x18b4, 4, &MUX_CLKCMU_ISPFE_NOC);
pub(super) static CLKCMU_MCSC_NOC: Source = Source::div(Cmu::Top, 0x18b8, 4, &MUX_CLKCMU_MCSC_NOC);
pub(super) static CLKCMU_MFC_MFC: Source = Source::div(Cmu::Top, 0x18bc, 4, &MUX_CLKCMU_MFC_MFC);
pub(super) static CLKCMU_MISC_NOC: Source = Source::div(Cmu::Top, 0x18c4, 4, &MUX_CLKCMU_MISC_NOC);
pub(super) static CLKCMU_MISC_SC: Source = Source::div(Cmu::Top, 0x18c8, 4, &MUX_CLKCMU_MISC_SC);
pub(super) static CLKCMU_NOCL0_NOC: Source =
    Source::div(Cmu::Top, 0x18cc, 4, &MUX_CLKCMU_NOCL0_NOC);
pub(super) static CLKCMU_NOCL1A_NOC: Source =
    Source::div(Cmu::Top, 0x18d0, 4, &MUX_CLKCMU_NOCL1A_NOC);
pub(super) static CLKCMU_NOCL1B_NOC: Source =
    Source::div(Cmu::Top, 0x18d4, 4, &MUX_CLKCMU_NOCL1B_NOC);
pub(super) static CLKCMU_NOCL2AA_NOC: Source =
    Source::div(Cmu::Top, 0x18d8, 4, &MUX_CLKCMU_NOCL2AA_NOC);
pub(super) static CLKCMU_NOCL2AB_NOC: Source =
    Source::div(Cmu::Top, 0x18dc, 4, &MUX_CLKCMU_NOCL2AB_NOC);
pub(super) static CLKCMU_PERIC0_IP: Source =
    Source::div(Cmu::Top, 0x18e4, 4, &MUX_CLKCMU_PERIC0_IP);
pub(super) static CLKCMU_PERIC0_NOC: Source =
    Source::div(Cmu::Top, 0x18e8, 4, &MUX_CLKCMU_PERIC0_NOC);
pub(super) static CLKCMU_PERIC1_IP: Source =
    Source::div(Cmu::Top, 0x18ec, 4, &MUX_CLKCMU_PERIC1_IP);
pub(super) static CLKCMU_PERIC1_NOC: Source =
    Source::div(Cmu::Top, 0x18f0, 4, &MUX_CLKCMU_PERIC1_NOC);
pub(super) static CLKCMU_RGBP_MCFP: Source =
    Source::div(Cmu::Top, 0x18f4, 4, &MUX_CLKCMU_RGBP_MCFP);
pub(super) static CLKCMU_RGBP_RGBP: Source =
    Source::div(Cmu::Top, 0x18f8, 4, &MUX_CLKCMU_RGBP_RGBP);
pub(super) static CLKCMU_TNR_ALIGN: Source =
    Source::div(Cmu::Top, 0x18fc, 4, &MUX_CLKCMU_TNR_ALIGN);
pub(super) static CLKCMU_TNR_MERGE: Source =
    Source::div(Cmu::Top, 0x1900, 4, &MUX_CLKCMU_TNR_MERGE);
pub(super) static CLKCMU_TPU_NOC: Source = Source::div(Cmu::Top, 0x1904, 4, &MUX_CLKCMU_TPU_NOC);
pub(super) static CLKCMU_TPU_TPU: Source = Source::div(Cmu::Top, 0x1908, 4, &MUX_CLKCMU_TPU_TPU);
pub(super) static CLKCMU_TPU_TPUCTL: Source =
    Source::div(Cmu::Top, 0x190c, 4, &MUX_CLKCMU_TPU_TPUCTL);
pub(super) static CLKCMU_YUVP_NOC: Source = Source::div(Cmu::Top, 0x1910, 4, &MUX_CLKCMU_YUVP_NOC);
pub(super) static CLKMUX_MIF_DDRPHY2X: Source = Source::mux(
    Cmu::Mif,
    0x0600,
    4,
    2,
    &[&OSC, &MUX_CLKCMU_MIF_SWITCH, &PLL_MIF_MAIN, &PLL_MIF_SUB],
);
pub(super) static DIV_CLK_APM_BOOST: Source =
    Source::div(Cmu::Apm, 0x1800, 2, &MUX_CLKCMU_APM_FUNC);
pub(super) static DIV_CLK_APM_USI0_UART: Source =
    Source::div(Cmu::Apm, 0x1810, 7, &MUX_CLKCMU_APM_FUNC);
pub(super) static DIV_CLK_APM_USI0_USI: Source =
    Source::div(Cmu::Apm, 0x1814, 7, &MUX_CLKCMU_APM_FUNC);
pub(super) static DIV_CLK_APM_USI1_UART: Source =
    Source::div(Cmu::Apm, 0x1818, 7, &MUX_CLKCMU_APM_FUNC);
pub(super) static DIV_CLK_BW_NOCP: Source =
    Source::div(Cmu::Bw, 0x1800, 3, &MUX_CLKCMU_BW_NOC_USER);
pub(super) static DIV_CLK_DPUB_NOCP: Source =
    Source::div(Cmu::Dpub, 0x1800, 3, &MUX_CLKCMU_DPUB_NOC_USER);
pub(super) static DIV_CLK_DPUF0_NOCP: Source =
    Source::div(Cmu::Dpuf0, 0x1800, 3, &MUX_CLKCMU_DPUF0_NOC_USER);
pub(super) static DIV_CLK_DPUF1_NOCP: Source =
    Source::div(Cmu::Dpuf1, 0x1800, 3, &MUX_CLKCMU_DPUF1_NOC_USER);
pub(super) static DIV_CLK_EH_NOCP: Source =
    Source::div(Cmu::Eh, 0x1800, 3, &MUX_CLKCMU_EH_NOC_USER);
pub(super) static DIV_CLK_G2D_NOCP: Source =
    Source::div(Cmu::G2d, 0x1800, 3, &MUX_CLKCMU_G2D_JPEG_USER);
pub(super) static DIV_CLK_GDC_NOCP: Source =
    Source::div(Cmu::Gdc, 0x1800, 3, &MUX_CLKCMU_GDC_GDC0_USER);
pub(super) static DIV_CLK_GSE_NOCP: Source =
    Source::div(Cmu::Gse, 0x1800, 3, &MUX_CLKCMU_GSE_NOC_USER);
pub(super) static DIV_CLK_HSI0_USB: Source = Source::div(Cmu::Hsi0, 0x1804, 6, &PLL_USB);
pub(super) static DIV_CLK_HSI0_USB32DRD: Source =
    Source::div(Cmu::Hsi0, 0x1808, 3, &MUX_CLKCMU_HSI0_USB20_USER);
pub(super) static DIV_CLK_HSI0_USI0: Source = Source::div(Cmu::Hsi0, 0x1814, 4, &MUX_CLK_HSI0_USI0);
pub(super) static DIV_CLK_HSI0_USI1: Source = Source::div(Cmu::Hsi0, 0x1818, 4, &MUX_CLK_HSI0_USI1);
pub(super) static DIV_CLK_HSI0_USI2: Source = Source::div(Cmu::Hsi0, 0x181c, 4, &MUX_CLK_HSI0_USI2);
pub(super) static DIV_CLK_HSI0_USI3: Source = Source::div(Cmu::Hsi0, 0x1820, 4, &MUX_CLK_HSI0_USI3);
pub(super) static DIV_CLK_HSI0_USI4: Source = Source::div(Cmu::Hsi0, 0x1824, 4, &MUX_CLK_HSI0_USI4);
pub(super) static DIV_CLK_ISPFE_NOCP: Source =
    Source::div(Cmu::Ispfe, 0x1804, 3, &MUX_CLKCMU_ISPFE_NOC_USER);
pub(super) static DIV_CLK_MCSC_NOCP: Source =
    Source::div(Cmu::Mcsc, 0x1800, 3, &MUX_CLKCMU_MCSC_NOC_USER);
pub(super) static DIV_CLK_MFC_NOCP: Source =
    Source::div(Cmu::Mfc, 0x1800, 3, &MUX_CLKCMU_MFC_MFC_USER);
pub(super) static DIV_CLK_MISC_NOCP: Source =
    Source::div(Cmu::Misc, 0x1808, 3, &MUX_CLKCMU_MISC_NOC_USER);
pub(super) static DIV_CLK_NOCL1A_NOCP: Source =
    Source::div(Cmu::Nocl1a, 0x1804, 3, &MUX_CLKCMU_NOCL1A_NOC_USER);
pub(super) static DIV_CLK_NOCL1B_NOCP: Source =
    Source::div(Cmu::Nocl1b, 0x1804, 4, &MUX_CLK_NOCL1B_NOC_OPTION1);
pub(super) static DIV_CLK_NOCL2AA_NOCP: Source =
    Source::div(Cmu::Nocl2aa, 0x1804, 3, &MUX_CLKCMU_NOCL2AA_NOC_USER);
pub(super) static DIV_CLK_NOCL2AB_NOCP: Source =
    Source::div(Cmu::Nocl2ab, 0x1804, 3, &MUX_CLKCMU_NOCL2AB_NOC_USER);
pub(super) static DIV_CLK_PERIC0_USI0_UART: Source =
    Source::div(Cmu::Peric0, 0x1808, 4, &MUX_CLKCMU_PERIC0_USI0_UART_USER);
pub(super) static DIV_CLK_PERIC0_USI14_USI: Source =
    Source::div(Cmu::Peric0, 0x180c, 4, &MUX_CLKCMU_PERIC0_USI14_USI_USER);
pub(super) static DIV_CLK_PERIC0_USI1_USI: Source =
    Source::div(Cmu::Peric0, 0x1810, 4, &MUX_CLKCMU_PERIC0_USI1_USI_USER);
pub(super) static DIV_CLK_PERIC0_USI2_USI: Source =
    Source::div(Cmu::Peric0, 0x1814, 4, &MUX_CLKCMU_PERIC0_USI2_USI_USER);
pub(super) static DIV_CLK_PERIC0_USI3_USI: Source =
    Source::div(Cmu::Peric0, 0x1818, 4, &MUX_CLKCMU_PERIC0_USI3_USI_USER);
pub(super) static DIV_CLK_PERIC0_USI4_USI: Source =
    Source::div(Cmu::Peric0, 0x181c, 4, &MUX_CLKCMU_PERIC0_USI4_USI_USER);
pub(super) static DIV_CLK_PERIC0_USI5_USI: Source =
    Source::div(Cmu::Peric0, 0x1820, 4, &MUX_CLKCMU_PERIC0_USI5_USI_USER);
pub(super) static DIV_CLK_PERIC0_USI6_USI: Source =
    Source::div(Cmu::Peric0, 0x1824, 4, &MUX_CLKCMU_PERIC0_USI6_USI_USER);
pub(super) static DIV_CLK_PERIC1_USI0_USI: Source =
    Source::div(Cmu::Peric1, 0x1808, 4, &MUX_CLKCMU_PERIC1_USI0_USI_USER);
pub(super) static DIV_CLK_PERIC1_USI10_USI: Source =
    Source::div(Cmu::Peric1, 0x180c, 4, &MUX_CLKCMU_PERIC1_USI10_USI_USER);
pub(super) static DIV_CLK_PERIC1_USI11_USI: Source =
    Source::div(Cmu::Peric1, 0x1810, 4, &MUX_CLKCMU_PERIC1_USI11_USI_USER);
pub(super) static DIV_CLK_PERIC1_USI12_USI: Source =
    Source::div(Cmu::Peric1, 0x1814, 4, &MUX_CLKCMU_PERIC1_USI12_USI_USER);
pub(super) static DIV_CLK_PERIC1_USI13_USI: Source =
    Source::div(Cmu::Peric1, 0x1818, 4, &MUX_CLKCMU_PERIC1_USI13_USI_USER);
pub(super) static DIV_CLK_PERIC1_USI15_USI: Source =
    Source::div(Cmu::Peric1, 0x181c, 4, &MUX_CLKCMU_PERIC1_USI15_USI_USER);
pub(super) static DIV_CLK_PERIC1_USI9_USI: Source =
    Source::div(Cmu::Peric1, 0x1824, 4, &MUX_CLKCMU_PERIC1_USI9_USI_USER);
pub(super) static DIV_CLK_RGBP_NOCP: Source =
    Source::div(Cmu::Rgbp, 0x1800, 3, &MUX_CLKCMU_RGBP_RGBP_USER);
pub(super) static DIV_CLK_TNR_NOCP: Source =
    Source::div(Cmu::Tnr, 0x1800, 3, &MUX_CLKCMU_TNR_MERGE_USER);
pub(super) static DIV_CLK_TPU_NOCP: Source =
    Source::div(Cmu::Tpu, 0x1804, 3, &MUX_CLKCMU_TPU_NOC_USER);
pub(super) static DIV_CLK_YUVP_NOCP: Source =
    Source::div(Cmu::Yuvp, 0x1800, 4, &MUX_CLKCMU_YUVP_NOC_USER);
pub(super) static I_CLK_HSI0_ALT: Source = Source::Fixed(213_000_000);
pub(super) static MUX_CLKCMU_APM_FUNC: Source = Source::mux(
    Cmu::Apm,
    0x1000,
    0,
    2,
    &[&OSC, &MUX_CLKCMU_APM_FUNCSRC, &PAD_CLK_APM, &OSC],
);
pub(super) static MUX_CLKCMU_APM_FUNCSRC: Source = Source::mux(
    Cmu::Apm,
    0x1004,
    0,
    2,
    &[
        &PLL_ALV_DIV2_APM,
        &PLL_ALV_DIV4_APM,
        &PLL_ALV_DIV16_APM,
        &PLL_ALV_DIV8_APM,
    ],
);
pub(super) static MUX_CLKCMU_BW_NOC: Source = Source::mux(
    Cmu::Top,
    0x100c,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_BW_NOC_USER: Source =
    Source::mux(Cmu::Bw, 0x0600, 4, 1, &[&OSC, &CLKCMU_BW_NOC]);
pub(super) static MUX_CLKCMU_CIS_CLK0: Source = Source::mux(
    Cmu::Top,
    0x1010,
    0,
    3,
    &[
        &OSC,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_CIS_CLK1: Source = Source::mux(
    Cmu::Top,
    0x1014,
    0,
    3,
    &[
        &OSC,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_CIS_CLK2: Source = Source::mux(
    Cmu::Top,
    0x1018,
    0,
    3,
    &[
        &OSC,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_CIS_CLK3: Source = Source::mux(
    Cmu::Top,
    0x101c,
    0,
    3,
    &[
        &OSC,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_CIS_CLK4: Source = Source::mux(
    Cmu::Top,
    0x1020,
    0,
    3,
    &[
        &OSC,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_CIS_CLK5: Source = Source::mux(
    Cmu::Top,
    0x1024,
    0,
    3,
    &[
        &OSC,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_CIS_CLK6: Source = Source::mux(
    Cmu::Top,
    0x1028,
    0,
    3,
    &[
        &OSC,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_CIS_CLK7: Source = Source::mux(
    Cmu::Top,
    0x102c,
    0,
    3,
    &[
        &OSC,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_DPUB_NOC: Source = Source::mux(
    Cmu::Top,
    0x1054,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_DPUB_NOC_USER: Source =
    Source::mux(Cmu::Dpub, 0x0610, 4, 1, &[&OSC, &CLKCMU_DPUB_NOC]);
pub(super) static MUX_CLKCMU_DPUF0_NOC: Source = Source::mux(
    Cmu::Top,
    0x1058,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_DPUF0_NOC_USER: Source =
    Source::mux(Cmu::Dpuf0, 0x0600, 4, 1, &[&OSC, &CLKCMU_DPUF0_NOC]);
pub(super) static MUX_CLKCMU_DPUF1_NOC: Source = Source::mux(
    Cmu::Top,
    0x105c,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_DPUF1_NOC_USER: Source =
    Source::mux(Cmu::Dpuf1, 0x0600, 4, 1, &[&OSC, &CLKCMU_DPUF1_NOC]);
pub(super) static MUX_CLKCMU_EH_NOC: Source = Source::mux(
    Cmu::Top,
    0x1060,
    0,
    3,
    &[
        &PLL_SHARED0_D2,
        &PLL_SHARED1_D2,
        &PLL_SHARED2_D1,
        &PLL_SHARED3_D1,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_DIV5,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_EH_NOC_USER: Source =
    Source::mux(Cmu::Eh, 0x0600, 4, 1, &[&OSC, &CLKCMU_EH_NOC]);
pub(super) static MUX_CLKCMU_G2D_G2D: Source = Source::mux(
    Cmu::Top,
    0x1064,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_G2D_G2D_USER: Source =
    Source::mux(Cmu::G2d, 0x0600, 4, 1, &[&OSC, &CLKCMU_G2D_G2D]);
pub(super) static MUX_CLKCMU_G2D_JPEG: Source = Source::mux(
    Cmu::Top,
    0x1068,
    0,
    3,
    &[
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_G2D_JPEG_USER: Source =
    Source::mux(Cmu::G2d, 0x0610, 4, 1, &[&OSC, &CLKCMU_G2D_JPEG]);
pub(super) static MUX_CLKCMU_GDC_GDC0: Source = Source::mux(
    Cmu::Top,
    0x107c,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_GDC_GDC0_USER: Source =
    Source::mux(Cmu::Gdc, 0x0600, 4, 1, &[&OSC, &CLKCMU_GDC_GDC0]);
pub(super) static MUX_CLKCMU_GDC_GDC1: Source = Source::mux(
    Cmu::Top,
    0x1080,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_GDC_GDC1_USER: Source =
    Source::mux(Cmu::Gdc, 0x0610, 4, 1, &[&OSC, &CLKCMU_GDC_GDC1]);
pub(super) static MUX_CLKCMU_GDC_LME: Source = Source::mux(
    Cmu::Top,
    0x1084,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_GDC_LME_USER: Source =
    Source::mux(Cmu::Gdc, 0x0620, 4, 1, &[&OSC, &CLKCMU_GDC_LME]);
pub(super) static MUX_CLKCMU_GSE_NOC: Source = Source::mux(
    Cmu::Top,
    0x1088,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_GSE_NOC_USER: Source =
    Source::mux(Cmu::Gse, 0x0600, 4, 1, &[&OSC, &CLKCMU_GSE_NOC]);
pub(super) static MUX_CLKCMU_HSI0_ALT_USER: Source =
    Source::mux(Cmu::Hsi0, 0x0600, 4, 1, &[&OSC, &I_CLK_HSI0_ALT]);
pub(super) static MUX_CLKCMU_HSI0_DPGTC: Source = Source::mux(
    Cmu::Top,
    0x108c,
    0,
    2,
    &[&OSC, &PLL_SHARED0_D4, &PLL_SHARED2_D2, &PLL_SPARE_D1],
);
pub(super) static MUX_CLKCMU_HSI0_DPGTC_USER: Source =
    Source::mux(Cmu::Hsi0, 0x0610, 4, 1, &[&OSC, &CLKCMU_HSI0_DPGTC]);
pub(super) static MUX_CLKCMU_HSI0_DPOSC: Source =
    Source::mux(Cmu::Top, 0x1090, 0, 1, &[&OSC, &PLL_SHARED2_D2]);
pub(super) static MUX_CLKCMU_HSI0_DPOSC_USER: Source =
    Source::mux(Cmu::Hsi0, 0x0670, 4, 1, &[&OSC, &CLKCMU_HSI0_DPOSC]);
pub(super) static MUX_CLKCMU_HSI0_NOC: Source = Source::mux(
    Cmu::Top,
    0x1094,
    0,
    3,
    &[
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_HSI0_NOC_USER: Source =
    Source::mux(Cmu::Hsi0, 0x0620, 4, 1, &[&OSC, &CLKCMU_HSI0_NOC]);
pub(super) static MUX_CLKCMU_HSI0_PERI: Source = Source::mux(
    Cmu::Top,
    0x1098,
    0,
    2,
    &[
        &PLL_SHARED0_D4,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_HSI0_PERI_USER: Source =
    Source::mux(Cmu::Hsi0, 0x0680, 4, 1, &[&OSC, &CLKCMU_HSI0_PERI]);
pub(super) static MUX_CLKCMU_HSI0_TCXO_USER: Source =
    Source::mux(Cmu::Hsi0, 0x0630, 4, 1, &[&OSC, &TCXO_HSI1_HSI0]);
pub(super) static MUX_CLKCMU_HSI0_USB20_USER: Source =
    Source::mux(Cmu::Hsi0, 0x0640, 4, 1, &[&OSC, &USB20PHY_PHY_CLOCK]);
pub(super) static MUX_CLKCMU_HSI0_USB32DRD: Source =
    Source::mux(Cmu::Top, 0x109c, 0, 1, &[&OSC, &PLL_SHARED2_D2]);
pub(super) static MUX_CLKCMU_HSI0_USB32DRD_USER: Source =
    Source::mux(Cmu::Hsi0, 0x0650, 4, 1, &[&OSC, &CLKCMU_HSI0_USB32DRD]);
pub(super) static MUX_CLKCMU_HSI1_NOC: Source = Source::mux(
    Cmu::Top,
    0x10a4,
    0,
    3,
    &[
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_HSI1_NOC_USER: Source =
    Source::mux(Cmu::Hsi1, 0x0600, 4, 1, &[&OSC, &CLKCMU_HSI1_NOC]);
pub(super) static MUX_CLKCMU_HSI1_PCIE: Source =
    Source::mux(Cmu::Top, 0x10a8, 0, 1, &[&OSC, &PLL_SHARED2_D2]);
pub(super) static MUX_CLKCMU_HSI1_PCIE_USER: Source =
    Source::mux(Cmu::Hsi1, 0x0610, 4, 1, &[&OSC, &CLKCMU_HSI1_PCIE]);
pub(super) static MUX_CLKCMU_HSI2_MMC_CARD: Source = Source::mux(
    Cmu::Top,
    0x10ac,
    0,
    2,
    &[
        &PLL_SHARED2_D1,
        &PLL_SHARED3_D1,
        &PLL_SHARED0_D4,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_HSI2_MMC_CARD_USER: Source =
    Source::mux(Cmu::Hsi2, 0x0600, 4, 1, &[&OSC, &CLKCMU_HSI2_MMC_CARD]);
pub(super) static MUX_CLKCMU_HSI2_NOC: Source = Source::mux(
    Cmu::Top,
    0x10b0,
    0,
    3,
    &[
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
        &OSC,
        &OSC,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_HSI2_NOC_USER: Source =
    Source::mux(Cmu::Hsi2, 0x0610, 4, 1, &[&OSC, &CLKCMU_HSI2_NOC]);
pub(super) static MUX_CLKCMU_HSI2_PCIE: Source =
    Source::mux(Cmu::Top, 0x10b4, 0, 1, &[&OSC, &PLL_SHARED2_D2]);
pub(super) static MUX_CLKCMU_HSI2_PCIE_USER: Source =
    Source::mux(Cmu::Hsi2, 0x0620, 4, 1, &[&OSC, &CLKCMU_HSI2_PCIE]);
pub(super) static MUX_CLKCMU_HSI2_UFS_EMBD: Source = Source::mux(
    Cmu::Top,
    0x10b8,
    0,
    2,
    &[&OSC, &PLL_SHARED0_D4, &PLL_SHARED2_D2, &PLL_SPARE_D1],
);
pub(super) static MUX_CLKCMU_HSI2_UFS_EMBD_USER: Source =
    Source::mux(Cmu::Hsi2, 0x0630, 4, 1, &[&OSC, &CLKCMU_HSI2_UFS_EMBD]);
pub(super) static MUX_CLKCMU_ISPFE_NOC: Source = Source::mux(
    Cmu::Top,
    0x10bc,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_ISPFE_NOC_USER: Source =
    Source::mux(Cmu::Ispfe, 0x0600, 4, 1, &[&OSC, &CLKCMU_ISPFE_NOC]);
pub(super) static MUX_CLKCMU_MCSC_NOC: Source = Source::mux(
    Cmu::Top,
    0x10c0,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_MCSC_NOC_USER: Source =
    Source::mux(Cmu::Mcsc, 0x0610, 4, 1, &[&OSC, &CLKCMU_MCSC_NOC]);
pub(super) static MUX_CLKCMU_MFC_MFC: Source = Source::mux(
    Cmu::Top,
    0x10c4,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_MFC_MFC_USER: Source =
    Source::mux(Cmu::Mfc, 0x0600, 4, 1, &[&OSC, &CLKCMU_MFC_MFC]);
pub(super) static MUX_CLKCMU_MIF_SWITCH: Source = Source::mux(
    Cmu::Top,
    0x10cc,
    0,
    3,
    &[
        &PLL_SHARED0_D1,
        &PLL_SHARED1_D1,
        &PLL_SHARED0_D2,
        &PLL_SHARED1_D2,
        &PLL_SHARED2_D1,
        &PLL_SHARED0_D3,
        &PLL_LF_MIF,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_MISC_NOC: Source = Source::mux(
    Cmu::Top,
    0x10d0,
    0,
    2,
    &[
        &PLL_SHARED0_D4,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_MISC_NOC_USER: Source =
    Source::mux(Cmu::Misc, 0x0600, 4, 1, &[&OSC, &CLKCMU_MISC_NOC]);
pub(super) static MUX_CLKCMU_MISC_SC: Source = Source::mux(
    Cmu::Top,
    0x10d4,
    0,
    2,
    &[
        &PLL_SHARED0_D4,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_MISC_SC_USER: Source =
    Source::mux(Cmu::Misc, 0x0610, 4, 1, &[&OSC, &CLKCMU_MISC_SC]);
pub(super) static MUX_CLKCMU_NOCL0_NOC: Source = Source::mux(
    Cmu::Top,
    0x10d8,
    0,
    3,
    &[
        &PLL_SHARED0_D2,
        &PLL_SHARED1_D2,
        &PLL_SHARED2_D1,
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_DIV5,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_NOCL0_NOC_USER: Source =
    Source::mux(Cmu::Nocl0, 0x0600, 4, 1, &[&OSC, &CLKCMU_NOCL0_NOC]);
pub(super) static MUX_CLKCMU_NOCL1A_NOC: Source = Source::mux(
    Cmu::Top,
    0x10dc,
    0,
    3,
    &[
        &PLL_SHARED0_D2,
        &PLL_SHARED1_D2,
        &PLL_SHARED2_D1,
        &PLL_SHARED3_D1,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_DIV5,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_NOCL1A_NOC_USER: Source =
    Source::mux(Cmu::Nocl1a, 0x0600, 4, 1, &[&OSC, &CLKCMU_NOCL1A_NOC]);
pub(super) static MUX_CLKCMU_NOCL1B_NOC: Source = Source::mux(
    Cmu::Top,
    0x10e0,
    0,
    3,
    &[
        &PLL_SHARED2_D1,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_NOCL1B_NOC_USER: Source =
    Source::mux(Cmu::Nocl1b, 0x0600, 4, 1, &[&OSC, &CLKCMU_NOCL1B_NOC]);
pub(super) static MUX_CLKCMU_NOCL2AA_NOC: Source = Source::mux(
    Cmu::Top,
    0x10e4,
    0,
    3,
    &[
        &PLL_SHARED2_D1,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_NOCL2AA_NOC_USER: Source =
    Source::mux(Cmu::Nocl2aa, 0x0600, 4, 1, &[&OSC, &CLKCMU_NOCL2AA_NOC]);
pub(super) static MUX_CLKCMU_NOCL2AB_NOC: Source = Source::mux(
    Cmu::Top,
    0x10e8,
    0,
    3,
    &[
        &PLL_SHARED2_D1,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_NOCL2AB_NOC_USER: Source =
    Source::mux(Cmu::Nocl2ab, 0x0600, 4, 1, &[&OSC, &CLKCMU_NOCL2AB_NOC]);
pub(super) static MUX_CLKCMU_PERIC0_IP: Source = Source::mux(
    Cmu::Top,
    0x10ec,
    0,
    2,
    &[
        &PLL_SHARED0_D4,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_PERIC0_NOC: Source = Source::mux(
    Cmu::Top,
    0x10f0,
    0,
    2,
    &[
        &PLL_SHARED0_D4,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_PERIC0_NOC_USER: Source =
    Source::mux(Cmu::Peric0, 0x0600, 4, 1, &[&OSC, &CLKCMU_PERIC0_NOC]);
pub(super) static MUX_CLKCMU_PERIC0_USI0_UART_USER: Source =
    Source::mux(Cmu::Peric0, 0x0620, 4, 1, &[&OSC, &CLKCMU_PERIC0_IP]);
pub(super) static MUX_CLKCMU_PERIC0_USI14_USI_USER: Source =
    Source::mux(Cmu::Peric0, 0x0640, 4, 1, &[&OSC, &CLKCMU_PERIC0_IP]);
pub(super) static MUX_CLKCMU_PERIC0_USI1_USI_USER: Source =
    Source::mux(Cmu::Peric0, 0x0650, 4, 1, &[&OSC, &CLKCMU_PERIC0_IP]);
pub(super) static MUX_CLKCMU_PERIC0_USI2_USI_USER: Source =
    Source::mux(Cmu::Peric0, 0x0660, 4, 1, &[&OSC, &CLKCMU_PERIC0_IP]);
pub(super) static MUX_CLKCMU_PERIC0_USI3_USI_USER: Source =
    Source::mux(Cmu::Peric0, 0x0670, 4, 1, &[&OSC, &CLKCMU_PERIC0_IP]);
pub(super) static MUX_CLKCMU_PERIC0_USI4_USI_USER: Source =
    Source::mux(Cmu::Peric0, 0x0680, 4, 1, &[&OSC, &CLKCMU_PERIC0_IP]);
pub(super) static MUX_CLKCMU_PERIC0_USI5_USI_USER: Source =
    Source::mux(Cmu::Peric0, 0x0690, 4, 1, &[&OSC, &CLKCMU_PERIC0_IP]);
pub(super) static MUX_CLKCMU_PERIC0_USI6_USI_USER: Source =
    Source::mux(Cmu::Peric0, 0x06a0, 4, 1, &[&OSC, &CLKCMU_PERIC0_IP]);
pub(super) static MUX_CLKCMU_PERIC1_IP: Source = Source::mux(
    Cmu::Top,
    0x10f4,
    0,
    2,
    &[
        &PLL_SHARED0_D4,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_PERIC1_NOC: Source = Source::mux(
    Cmu::Top,
    0x10f8,
    0,
    2,
    &[
        &PLL_SHARED0_D4,
        &PLL_SHARED2_D2,
        &PLL_SHARED3_D2,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_PERIC1_NOC_USER: Source =
    Source::mux(Cmu::Peric1, 0x0610, 4, 1, &[&OSC, &CLKCMU_PERIC1_NOC]);
pub(super) static MUX_CLKCMU_PERIC1_USI0_USI_USER: Source =
    Source::mux(Cmu::Peric1, 0x0620, 4, 1, &[&OSC, &CLKCMU_PERIC1_IP]);
pub(super) static MUX_CLKCMU_PERIC1_USI10_USI_USER: Source =
    Source::mux(Cmu::Peric1, 0x0630, 4, 1, &[&OSC, &CLKCMU_PERIC1_IP]);
pub(super) static MUX_CLKCMU_PERIC1_USI11_USI_USER: Source =
    Source::mux(Cmu::Peric1, 0x0640, 4, 1, &[&OSC, &CLKCMU_PERIC1_IP]);
pub(super) static MUX_CLKCMU_PERIC1_USI12_USI_USER: Source =
    Source::mux(Cmu::Peric1, 0x0650, 4, 1, &[&OSC, &CLKCMU_PERIC1_IP]);
pub(super) static MUX_CLKCMU_PERIC1_USI13_USI_USER: Source =
    Source::mux(Cmu::Peric1, 0x0660, 4, 1, &[&OSC, &CLKCMU_PERIC1_IP]);
pub(super) static MUX_CLKCMU_PERIC1_USI15_USI_USER: Source =
    Source::mux(Cmu::Peric1, 0x0670, 4, 1, &[&OSC, &CLKCMU_PERIC1_IP]);
pub(super) static MUX_CLKCMU_PERIC1_USI9_USI_USER: Source =
    Source::mux(Cmu::Peric1, 0x0690, 4, 1, &[&OSC, &CLKCMU_PERIC1_IP]);
pub(super) static MUX_CLKCMU_RGBP_MCFP: Source = Source::mux(
    Cmu::Top,
    0x10fc,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_RGBP_MCFP_USER: Source =
    Source::mux(Cmu::Rgbp, 0x0600, 4, 1, &[&OSC, &CLKCMU_RGBP_MCFP]);
pub(super) static MUX_CLKCMU_RGBP_RGBP: Source = Source::mux(
    Cmu::Top,
    0x1100,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_RGBP_RGBP_USER: Source =
    Source::mux(Cmu::Rgbp, 0x0610, 4, 1, &[&OSC, &CLKCMU_RGBP_RGBP]);
pub(super) static MUX_CLKCMU_TNR_ALIGN: Source = Source::mux(
    Cmu::Top,
    0x1104,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_TNR_ALIGN_USER: Source =
    Source::mux(Cmu::Tnr, 0x0600, 4, 1, &[&OSC, &CLKCMU_TNR_ALIGN]);
pub(super) static MUX_CLKCMU_TNR_MERGE: Source = Source::mux(
    Cmu::Top,
    0x1108,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_TNR_MERGE_USER: Source =
    Source::mux(Cmu::Tnr, 0x0610, 4, 1, &[&OSC, &CLKCMU_TNR_MERGE]);
pub(super) static MUX_CLKCMU_TPU_NOC: Source = Source::mux(
    Cmu::Top,
    0x1114,
    0,
    3,
    &[
        &PLL_SHARED0_D2,
        &PLL_SHARED1_D2,
        &PLL_SHARED2_D1,
        &PLL_SHARED3_D1,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_TPU_NOC_USER: Source =
    Source::mux(Cmu::Tpu, 0x0600, 4, 1, &[&OSC, &CLKCMU_TPU_NOC]);
pub(super) static MUX_CLKCMU_TPU_TPU: Source = Source::mux(
    Cmu::Top,
    0x1118,
    0,
    3,
    &[
        &PLL_SHARED0_D2,
        &PLL_SHARED1_D2,
        &PLL_SHARED2_D1,
        &PLL_SHARED3_D1,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_TPU_TPUCTL: Source = Source::mux(
    Cmu::Top,
    0x111c,
    0,
    3,
    &[
        &PLL_SHARED0_D2,
        &PLL_SHARED1_D2,
        &PLL_SHARED2_D1,
        &PLL_SHARED3_D1,
        &PLL_SHARED0_D3,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SPARE_D1,
    ],
);
pub(super) static MUX_CLKCMU_TPU_TPUCTL_USER: Source =
    Source::mux(Cmu::Tpu, 0x0610, 4, 1, &[&OSC, &CLKCMU_TPU_TPUCTL]);
pub(super) static MUX_CLKCMU_TPU_TPU_USER: Source =
    Source::mux(Cmu::Tpu, 0x0620, 4, 1, &[&OSC, &CLKCMU_TPU_TPU]);
pub(super) static MUX_CLKCMU_YUVP_NOC: Source = Source::mux(
    Cmu::Top,
    0x1120,
    0,
    3,
    &[
        &PLL_SHARED0_D3,
        &PLL_SHARED3_D1,
        &PLL_SHARED1_D3,
        &PLL_SHARED0_D4,
        &PLL_SHARED1_D4,
        &PLL_SHARED2_D2,
        &PLL_SPARE_D1,
        &OSC,
    ],
);
pub(super) static MUX_CLKCMU_YUVP_NOC_USER: Source =
    Source::mux(Cmu::Yuvp, 0x0600, 4, 1, &[&OSC, &CLKCMU_YUVP_NOC]);
pub(super) static MUX_CLK_HSI0_NOC: Source = Source::mux(
    Cmu::Hsi0,
    0x1000,
    0,
    1,
    &[&MUX_CLKCMU_HSI0_NOC_USER, &MUX_CLKCMU_HSI0_ALT_USER],
);
pub(super) static MUX_CLK_HSI0_USB20_REF: Source = Source::mux(
    Cmu::Hsi0,
    0x1004,
    0,
    1,
    &[&DIV_CLK_HSI0_USB, &MUX_CLKCMU_HSI0_TCXO_USER],
);
pub(super) static MUX_CLK_HSI0_USB32DRD: Source = Source::mux(
    Cmu::Hsi0,
    0x1008,
    0,
    2,
    &[
        &DIV_CLK_HSI0_USB,
        &MUX_CLKCMU_HSI0_TCXO_USER,
        &MUX_CLKCMU_HSI0_USB32DRD_USER,
        &DIV_CLK_HSI0_USB32DRD,
    ],
);
pub(super) static MUX_CLK_HSI0_USI0: Source =
    Source::mux(Cmu::Hsi0, 0x1014, 0, 1, &[&MUX_CLKCMU_HSI0_PERI_USER, &OSC]);
pub(super) static MUX_CLK_HSI0_USI1: Source =
    Source::mux(Cmu::Hsi0, 0x1018, 0, 1, &[&MUX_CLKCMU_HSI0_PERI_USER, &OSC]);
pub(super) static MUX_CLK_HSI0_USI2: Source =
    Source::mux(Cmu::Hsi0, 0x101c, 0, 1, &[&MUX_CLKCMU_HSI0_PERI_USER, &OSC]);
pub(super) static MUX_CLK_HSI0_USI3: Source =
    Source::mux(Cmu::Hsi0, 0x1020, 0, 1, &[&MUX_CLKCMU_HSI0_PERI_USER, &OSC]);
pub(super) static MUX_CLK_HSI0_USI4: Source =
    Source::mux(Cmu::Hsi0, 0x1024, 0, 1, &[&MUX_CLKCMU_HSI0_PERI_USER, &OSC]);
pub(super) static MUX_CLK_NOCL1B_NOC_OPTION1: Source = Source::mux(
    Cmu::Nocl1b,
    0x1000,
    0,
    1,
    &[&MUX_CLKCMU_NOCL1B_NOC_USER, &DIV_CLK_APM_BOOST],
);
pub(super) static MUX_CLK_TPU_TPU: Source = Source::mux(
    Cmu::Tpu,
    0x1004,
    0,
    1,
    &[&PLL_TPU, &MUX_CLKCMU_TPU_TPU_USER],
);
pub(super) static MUX_CLK_TPU_TPUCTL: Source = Source::mux(
    Cmu::Tpu,
    0x1008,
    0,
    1,
    &[&PLL_TPU, &MUX_CLKCMU_TPU_TPUCTL_USER],
);
pub(super) static PAD_CLK_APM: Source = Source::Fixed(100_000_000);
pub(super) static PLL_ALV_DIV16_APM: Source = Source::Fixed(50_000_000);
pub(super) static PLL_ALV_DIV2_APM: Source = Source::Fixed(400_000_000);
pub(super) static PLL_ALV_DIV4_APM: Source = Source::Fixed(200_000_000);
pub(super) static PLL_ALV_DIV8_APM: Source = Source::Fixed(100_000_000);
pub(super) static PLL_LF_MIF: Source = Source::pll(Cmu::Top, 0x010c);
pub(super) static PLL_MIF_MAIN: Source = Source::pll(Cmu::Mif, 0x010c);
pub(super) static PLL_MIF_SUB: Source = Source::pll(Cmu::Mif, 0x014c);
pub(super) static PLL_SHARED0_D1: Source = Source::pll(Cmu::Top, 0x014c);
pub(super) static PLL_SHARED0_D2: Source = Source::Fixed(1_067_000_000);
pub(super) static PLL_SHARED0_D3: Source = Source::Fixed(711_000_000);
pub(super) static PLL_SHARED0_D4: Source = Source::Fixed(534_000_000);
pub(super) static PLL_SHARED0_DIV5: Source = Source::div(Cmu::Top, 0x191c, 3, &PLL_SHARED0_D1);
pub(super) static PLL_SHARED1_D1: Source = Source::pll(Cmu::Top, 0x018c);
pub(super) static PLL_SHARED1_D2: Source = Source::Fixed(933_000_000);
pub(super) static PLL_SHARED1_D3: Source = Source::Fixed(622_000_000);
pub(super) static PLL_SHARED1_D4: Source = Source::Fixed(467_000_000);
pub(super) static PLL_SHARED2_D1: Source = Source::pll(Cmu::Top, 0x01cc);
pub(super) static PLL_SHARED2_D2: Source = Source::Fixed(400_000_000);
pub(super) static PLL_SHARED3_D1: Source = Source::pll(Cmu::Top, 0x020c);
pub(super) static PLL_SHARED3_D2: Source = Source::Fixed(333_000_000);
pub(super) static PLL_SPARE_D1: Source = Source::pll(Cmu::Top, 0x024c);
pub(super) static PLL_TPU: Source = Source::pll(Cmu::Tpu, 0x010c);
pub(super) static PLL_USB: Source = Source::pll(Cmu::Hsi0, 0x010c);
pub(super) static TCXO_HSI1_HSI0: Source = Source::Tcxo;
pub(super) static USB20PHY_PHY_CLOCK: Source = Source::Fixed(120_000_000);

/// cmucal_vclk_div_clk_hsi0_usix_lut.
pub(super) static HSI_USI: &[Step] = &[
    Step {
        nominal: 400_000_000,
        ratio: 1,
        parent: Some(0),
    },
    Step {
        nominal: 200_000_000,
        ratio: 2,
        parent: Some(0),
    },
    Step {
        nominal: 100_000_000,
        ratio: 4,
        parent: Some(0),
    },
    Step {
        nominal: 80_000_000,
        ratio: 5,
        parent: Some(0),
    },
    Step {
        nominal: 50_000_000,
        ratio: 8,
        parent: Some(0),
    },
    Step {
        nominal: 40_000_000,
        ratio: 10,
        parent: Some(0),
    },
    Step {
        nominal: 24_000_000,
        ratio: 1,
        parent: Some(1),
    },
    Step {
        nominal: 12_000_000,
        ratio: 2,
        parent: Some(1),
    },
    Step {
        nominal: 8_000_000,
        ratio: 3,
        parent: Some(1),
    },
    Step {
        nominal: 4_000_000,
        ratio: 6,
        parent: Some(1),
    },
];

/// cmucal_vclk_div_clk_peric0_usi0_uart_lut.
pub(super) static PERIC_UART: &[Step] = &[Step {
    nominal: 200_000_000,
    ratio: 2,
    parent: None,
}];

/// cmucal_vclk_div_clk_pericx_usix_usi_lut.
pub(super) static PERIC_USI: &[Step] = &[
    Step {
        nominal: 400_000_000,
        ratio: 1,
        parent: Some(1),
    },
    Step {
        nominal: 200_000_000,
        ratio: 2,
        parent: Some(1),
    },
    Step {
        nominal: 100_000_000,
        ratio: 4,
        parent: Some(1),
    },
    Step {
        nominal: 50_000_000,
        ratio: 8,
        parent: Some(1),
    },
    Step {
        nominal: 40_000_000,
        ratio: 10,
        parent: Some(1),
    },
    Step {
        nominal: 24_000_000,
        ratio: 1,
        parent: Some(0),
    },
    Step {
        nominal: 12_000_000,
        ratio: 2,
        parent: Some(0),
    },
    Step {
        nominal: 8_000_000,
        ratio: 3,
        parent: Some(0),
    },
    Step {
        nominal: 4_000_000,
        ratio: 6,
        parent: Some(0),
    },
];
