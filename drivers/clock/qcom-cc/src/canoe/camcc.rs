// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/camcc-canoe.c, vdd-level.h and
// include/dt-bindings/clock/qcom,camcc-canoe.h.
// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
//! Canoe camera clock controller.
use super::{Poke, Profile, clock, gate, pll, post, root};
use crate::tree::{
    Descriptor, Frequency, Halt, Input, Kind, Layout, Limits, Mode, Mux, Rail, Source, Trim,
};
/// cam top ahb clk.
pub const CAM_CC_CAM_TOP_AHB_CLK: u16 = 0;
/// cam top fast ahb clk.
pub const CAM_CC_CAM_TOP_FAST_AHB_CLK: u16 = 1;
/// camnoc dcd xo clk (always on or unassigned).
pub const CAM_CC_CAMNOC_DCD_XO_CLK: u16 = 2;
/// camnoc nrt axi clk.
pub const CAM_CC_CAMNOC_NRT_AXI_CLK: u16 = 3;
/// camnoc nrt cre clk.
pub const CAM_CC_CAMNOC_NRT_CRE_CLK: u16 = 4;
/// camnoc nrt ipe nps clk.
pub const CAM_CC_CAMNOC_NRT_IPE_NPS_CLK: u16 = 5;
/// camnoc nrt ofe main clk.
pub const CAM_CC_CAMNOC_NRT_OFE_MAIN_CLK: u16 = 6;
/// camnoc rt axi clk.
pub const CAM_CC_CAMNOC_RT_AXI_CLK: u16 = 7;
/// camnoc rt axi clk src.
pub const CAM_CC_CAMNOC_RT_AXI_CLK_SRC: u16 = 8;
/// camnoc rt ife lite clk.
pub const CAM_CC_CAMNOC_RT_IFE_LITE_CLK: u16 = 9;
/// camnoc rt tfe 0 main clk.
pub const CAM_CC_CAMNOC_RT_TFE_0_MAIN_CLK: u16 = 10;
/// camnoc rt tfe 1 main clk.
pub const CAM_CC_CAMNOC_RT_TFE_1_MAIN_CLK: u16 = 11;
/// camnoc rt tfe 2 main clk.
pub const CAM_CC_CAMNOC_RT_TFE_2_MAIN_CLK: u16 = 12;
/// camnoc xo clk.
pub const CAM_CC_CAMNOC_XO_CLK: u16 = 13;
/// cci 0 clk.
pub const CAM_CC_CCI_0_CLK: u16 = 14;
/// cci 0 clk src.
pub const CAM_CC_CCI_0_CLK_SRC: u16 = 15;
/// cci 1 clk.
pub const CAM_CC_CCI_1_CLK: u16 = 16;
/// cci 1 clk src.
pub const CAM_CC_CCI_1_CLK_SRC: u16 = 17;
/// cci 2 clk.
pub const CAM_CC_CCI_2_CLK: u16 = 18;
/// cci 2 clk src.
pub const CAM_CC_CCI_2_CLK_SRC: u16 = 19;
/// core ahb clk.
pub const CAM_CC_CORE_AHB_CLK: u16 = 20;
/// cphy rx clk src.
pub const CAM_CC_CPHY_RX_CLK_SRC: u16 = 21;
/// cre ahb clk.
pub const CAM_CC_CRE_AHB_CLK: u16 = 22;
/// cre clk.
pub const CAM_CC_CRE_CLK: u16 = 23;
/// cre clk src.
pub const CAM_CC_CRE_CLK_SRC: u16 = 24;
/// csi0phytimer clk.
pub const CAM_CC_CSI0PHYTIMER_CLK: u16 = 25;
/// csi0phytimer clk src.
pub const CAM_CC_CSI0PHYTIMER_CLK_SRC: u16 = 26;
/// csi1phytimer clk.
pub const CAM_CC_CSI1PHYTIMER_CLK: u16 = 27;
/// csi1phytimer clk src.
pub const CAM_CC_CSI1PHYTIMER_CLK_SRC: u16 = 28;
/// csi2phytimer clk.
pub const CAM_CC_CSI2PHYTIMER_CLK: u16 = 29;
/// csi2phytimer clk src.
pub const CAM_CC_CSI2PHYTIMER_CLK_SRC: u16 = 30;
/// csi3phytimer clk.
pub const CAM_CC_CSI3PHYTIMER_CLK: u16 = 31;
/// csi3phytimer clk src.
pub const CAM_CC_CSI3PHYTIMER_CLK_SRC: u16 = 32;
/// csi4phytimer clk.
pub const CAM_CC_CSI4PHYTIMER_CLK: u16 = 33;
/// csi4phytimer clk src.
pub const CAM_CC_CSI4PHYTIMER_CLK_SRC: u16 = 34;
/// csi5phytimer clk.
pub const CAM_CC_CSI5PHYTIMER_CLK: u16 = 35;
/// csi5phytimer clk src.
pub const CAM_CC_CSI5PHYTIMER_CLK_SRC: u16 = 36;
/// csid clk.
pub const CAM_CC_CSID_CLK: u16 = 37;
/// csid clk src.
pub const CAM_CC_CSID_CLK_SRC: u16 = 38;
/// csid csiphy rx clk.
pub const CAM_CC_CSID_CSIPHY_RX_CLK: u16 = 39;
/// csiphy0 clk.
pub const CAM_CC_CSIPHY0_CLK: u16 = 40;
/// csiphy1 clk.
pub const CAM_CC_CSIPHY1_CLK: u16 = 41;
/// csiphy2 clk.
pub const CAM_CC_CSIPHY2_CLK: u16 = 42;
/// csiphy3 clk.
pub const CAM_CC_CSIPHY3_CLK: u16 = 43;
/// csiphy4 clk.
pub const CAM_CC_CSIPHY4_CLK: u16 = 44;
/// csiphy5 clk.
pub const CAM_CC_CSIPHY5_CLK: u16 = 45;
/// drv ahb clk (always on or unassigned).
pub const CAM_CC_DRV_AHB_CLK: u16 = 46;
/// drv xo clk (always on or unassigned).
pub const CAM_CC_DRV_XO_CLK: u16 = 47;
/// fast ahb clk src.
pub const CAM_CC_FAST_AHB_CLK_SRC: u16 = 48;
/// gdsc clk (always on or unassigned).
pub const CAM_CC_GDSC_CLK: u16 = 49;
/// icp 0 ahb clk.
pub const CAM_CC_ICP_0_AHB_CLK: u16 = 50;
/// icp 0 clk.
pub const CAM_CC_ICP_0_CLK: u16 = 51;
/// icp 0 clk src.
pub const CAM_CC_ICP_0_CLK_SRC: u16 = 52;
/// icp 1 ahb clk.
pub const CAM_CC_ICP_1_AHB_CLK: u16 = 53;
/// icp 1 clk.
pub const CAM_CC_ICP_1_CLK: u16 = 54;
/// icp 1 clk src.
pub const CAM_CC_ICP_1_CLK_SRC: u16 = 55;
/// ife lite ahb clk.
pub const CAM_CC_IFE_LITE_AHB_CLK: u16 = 56;
/// ife lite clk.
pub const CAM_CC_IFE_LITE_CLK: u16 = 57;
/// ife lite clk src.
pub const CAM_CC_IFE_LITE_CLK_SRC: u16 = 58;
/// ife lite cphy rx clk.
pub const CAM_CC_IFE_LITE_CPHY_RX_CLK: u16 = 59;
/// ife lite csid clk.
pub const CAM_CC_IFE_LITE_CSID_CLK: u16 = 60;
/// ife lite csid clk src.
pub const CAM_CC_IFE_LITE_CSID_CLK_SRC: u16 = 61;
/// ipe nps ahb clk.
pub const CAM_CC_IPE_NPS_AHB_CLK: u16 = 62;
/// ipe nps clk.
pub const CAM_CC_IPE_NPS_CLK: u16 = 63;
/// ipe nps clk src.
pub const CAM_CC_IPE_NPS_CLK_SRC: u16 = 64;
/// ipe nps fast ahb clk.
pub const CAM_CC_IPE_NPS_FAST_AHB_CLK: u16 = 65;
/// ipe pps clk.
pub const CAM_CC_IPE_PPS_CLK: u16 = 66;
/// ipe pps fast ahb clk.
pub const CAM_CC_IPE_PPS_FAST_AHB_CLK: u16 = 67;
/// jpeg clk.
pub const CAM_CC_JPEG_CLK: u16 = 68;
/// jpeg clk src.
pub const CAM_CC_JPEG_CLK_SRC: u16 = 69;
/// ofe ahb clk.
pub const CAM_CC_OFE_AHB_CLK: u16 = 70;
/// ofe anchor clk.
pub const CAM_CC_OFE_ANCHOR_CLK: u16 = 71;
/// ofe anchor fast ahb clk.
pub const CAM_CC_OFE_ANCHOR_FAST_AHB_CLK: u16 = 72;
/// ofe clk src.
pub const CAM_CC_OFE_CLK_SRC: u16 = 73;
/// ofe hdr clk.
pub const CAM_CC_OFE_HDR_CLK: u16 = 74;
/// ofe hdr fast ahb clk.
pub const CAM_CC_OFE_HDR_FAST_AHB_CLK: u16 = 75;
/// ofe main clk.
pub const CAM_CC_OFE_MAIN_CLK: u16 = 76;
/// ofe main fast ahb clk.
pub const CAM_CC_OFE_MAIN_FAST_AHB_CLK: u16 = 77;
/// pll0.
pub const CAM_CC_PLL0: u16 = 78;
/// pll0 out even.
pub const CAM_CC_PLL0_OUT_EVEN: u16 = 79;
/// pll0 out odd.
pub const CAM_CC_PLL0_OUT_ODD: u16 = 80;
/// pll1.
pub const CAM_CC_PLL1: u16 = 81;
/// pll1 out even.
pub const CAM_CC_PLL1_OUT_EVEN: u16 = 82;
/// pll2.
pub const CAM_CC_PLL2: u16 = 83;
/// pll2 out even.
pub const CAM_CC_PLL2_OUT_EVEN: u16 = 84;
/// pll3.
pub const CAM_CC_PLL3: u16 = 85;
/// pll3 out even.
pub const CAM_CC_PLL3_OUT_EVEN: u16 = 86;
/// pll4.
pub const CAM_CC_PLL4: u16 = 87;
/// pll4 out even.
pub const CAM_CC_PLL4_OUT_EVEN: u16 = 88;
/// pll5.
pub const CAM_CC_PLL5: u16 = 89;
/// pll5 out even.
pub const CAM_CC_PLL5_OUT_EVEN: u16 = 90;
/// pll6.
pub const CAM_CC_PLL6: u16 = 91;
/// pll6 out even.
pub const CAM_CC_PLL6_OUT_EVEN: u16 = 92;
/// pll6 out odd.
pub const CAM_CC_PLL6_OUT_ODD: u16 = 93;
/// pll7.
pub const CAM_CC_PLL7: u16 = 94;
/// pll7 out even.
pub const CAM_CC_PLL7_OUT_EVEN: u16 = 95;
/// qdss debug clk.
pub const CAM_CC_QDSS_DEBUG_CLK: u16 = 96;
/// qdss debug clk src.
pub const CAM_CC_QDSS_DEBUG_CLK_SRC: u16 = 97;
/// qdss debug xo clk.
pub const CAM_CC_QDSS_DEBUG_XO_CLK: u16 = 98;
/// sleep clk (always on or unassigned).
pub const CAM_CC_SLEEP_CLK: u16 = 99;
/// slow ahb clk src.
pub const CAM_CC_SLOW_AHB_CLK_SRC: u16 = 100;
/// tfe 0 bayer clk.
pub const CAM_CC_TFE_0_BAYER_CLK: u16 = 101;
/// tfe 0 bayer fast ahb clk.
pub const CAM_CC_TFE_0_BAYER_FAST_AHB_CLK: u16 = 102;
/// tfe 0 clk src.
pub const CAM_CC_TFE_0_CLK_SRC: u16 = 103;
/// tfe 0 main clk.
pub const CAM_CC_TFE_0_MAIN_CLK: u16 = 104;
/// tfe 0 main fast ahb clk.
pub const CAM_CC_TFE_0_MAIN_FAST_AHB_CLK: u16 = 105;
/// tfe 1 bayer clk.
pub const CAM_CC_TFE_1_BAYER_CLK: u16 = 106;
/// tfe 1 bayer fast ahb clk.
pub const CAM_CC_TFE_1_BAYER_FAST_AHB_CLK: u16 = 107;
/// tfe 1 clk src.
pub const CAM_CC_TFE_1_CLK_SRC: u16 = 108;
/// tfe 1 main clk.
pub const CAM_CC_TFE_1_MAIN_CLK: u16 = 109;
/// tfe 1 main fast ahb clk.
pub const CAM_CC_TFE_1_MAIN_FAST_AHB_CLK: u16 = 110;
/// tfe 2 bayer clk.
pub const CAM_CC_TFE_2_BAYER_CLK: u16 = 111;
/// tfe 2 bayer fast ahb clk.
pub const CAM_CC_TFE_2_BAYER_FAST_AHB_CLK: u16 = 112;
/// tfe 2 clk src.
pub const CAM_CC_TFE_2_CLK_SRC: u16 = 113;
/// tfe 2 main clk.
pub const CAM_CC_TFE_2_MAIN_CLK: u16 = 114;
/// tfe 2 main fast ahb clk.
pub const CAM_CC_TFE_2_MAIN_FAST_AHB_CLK: u16 = 115;
/// tracenoc tpdm 1 cmb clk.
pub const CAM_CC_TRACENOC_TPDM_1_CMB_CLK: u16 = 116;
/// xo clk src.
pub const CAM_CC_XO_CLK_SRC: u16 = 117;
const VDD_0: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (200_000_000, 56),
        (300_000_000, 64),
        (400_000_000, 128),
        (480_000_000, 192),
    ],
)
.with(&[Rail::Mxc]);
const VDD_1: Limits = Limits::new(Rail::Mmcx, &[(37_500_000, 56)]);
const VDD_2: Limits = Limits::new(
    Rail::Mmcx,
    &[(266_666_667, 56), (400_000_000, 64), (480_000_000, 128)],
)
.with(&[Rail::Mx, Rail::Mxc]);
const VDD_3: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (137_142_857, 56),
        (200_000_000, 64),
        (400_000_000, 128),
        (480_000_000, 192),
        (600_000_000, 256),
    ],
);
const VDD_4: Limits = Limits::new(Rail::Mxc, &[(400_000_000, 56)]);
const VDD_5: Limits = Limits::new(Rail::Mx, &[(400_000_000, 56)]);
const VDD_6: Limits = Limits::new(
    Rail::Mmcx,
    &[(266_666_667, 56), (400_000_000, 64), (480_000_000, 128)],
)
.with(&[Rail::Mxc]);
const VDD_7: Limits = Limits::new(
    Rail::Mmcx,
    &[(213_333_333, 56), (300_000_000, 64), (400_000_000, 256)],
)
.with(&[Rail::Mxc]);
const VDD_8: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (500_000_000, 56),
        (600_000_000, 64),
        (740_000_000, 128),
        (875_000_000, 192),
        (1_000_000_000, 256),
    ],
)
.with(&[Rail::Mxc]);
const VDD_9: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (332_500_000, 56),
        (475_000_000, 64),
        (575_000_000, 128),
        (675_000_000, 192),
        (825_000_000, 256),
    ],
)
.with(&[Rail::Mxc]);
const VDD_10: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (137_142_857, 56),
        (200_000_000, 64),
        (400_000_000, 128),
        (480_000_000, 192),
        (600_000_000, 256),
    ],
)
.with(&[Rail::Mxc]);
const VDD_11: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (338_800_000, 56),
        (484_000_000, 64),
        (586_000_000, 128),
        (688_000_000, 192),
        (841_000_000, 256),
    ],
)
.with(&[Rail::Mxc]);
const VDD_12: Limits = Limits::new(
    Rail::Mxc,
    &[
        (621_000_000, 52),
        (1_600_000_000, 56),
        (2_000_000_000, 256),
        (2_500_000_000, 384),
    ],
);
const VDD_13: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (40_000_000, 56),
        (60_000_000, 64),
        (120_000_000, 128),
        (240_000_000, 192),
    ],
);
const VDD_14: Limits =
    Limits::new(Rail::Mmcx, &[(56_470_588, 56), (80_000_000, 64)]).with(&[Rail::Mxc]);
const VDD_15: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (360_280_000, 56),
        (480_000_000, 64),
        (630_000_000, 128),
        (716_000_000, 192),
        (833_000_000, 256),
    ],
)
.with(&[Rail::Mxc]);
const VDD_16: Limits = Limits::new(Rail::Mmcx, &[(19_200_000, 56)]);
const TRIM_0: Trim = Trim {
    l: 0x3e,
    cal: 0x44,
    alpha: 0x8000,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x8408, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: true,
    boost: true,
};
const TRIM_1: Trim = Trim {
    l: 0x22,
    cal: 0x44,
    alpha: 0xa2aa,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x408, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: true,
    boost: false,
};
const TRIM_2: Trim = Trim {
    l: 0x23,
    cal: 0x44,
    alpha: 0x4aaa,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x408, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: true,
    boost: false,
};
const TRIM_3: Trim = Trim {
    l: 0x25,
    cal: 0x44,
    alpha: 0x8777,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x408, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: false,
    boost: false,
};
const TRIM_4: Trim = Trim {
    l: 0x32,
    cal: 0x44,
    alpha: 0x0,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x8408, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: true,
    boost: false,
};
const TRIM_5: Trim = Trim {
    l: 0x34,
    cal: 0x44,
    alpha: 0x1555,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x408, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: true,
    boost: false,
};
const MUX_0: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(CAM_CC_PLL0)),
    Mux(2, Source::Local(CAM_CC_PLL0_OUT_EVEN)),
    Mux(3, Source::Local(CAM_CC_PLL0_OUT_ODD)),
    Mux(4, Source::Local(CAM_CC_PLL6_OUT_ODD)),
    Mux(5, Source::Local(CAM_CC_PLL6_OUT_EVEN)),
];
const MUX_1: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(CAM_CC_PLL0)),
    Mux(2, Source::Local(CAM_CC_PLL0_OUT_EVEN)),
    Mux(3, Source::Local(CAM_CC_PLL0_OUT_ODD)),
    Mux(6, Source::Local(CAM_CC_PLL7_OUT_EVEN)),
];
const MUX_2: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(4, Source::Local(CAM_CC_PLL1_OUT_EVEN)),
];
const MUX_3: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(5, Source::Local(CAM_CC_PLL2_OUT_EVEN)),
];
const MUX_4: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(6, Source::Local(CAM_CC_PLL3_OUT_EVEN)),
];
const MUX_5: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(6, Source::Local(CAM_CC_PLL4_OUT_EVEN)),
];
const MUX_6: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(6, Source::Local(CAM_CC_PLL5_OUT_EVEN)),
];
const MUX_7: &[Mux] = &[Mux(0, Source::Input(Input::Xo))];
const RATES_0: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(200_000_000, 2, 5, 0, 0),
    Frequency::new(300_000_000, 2, 3, 0, 0),
    Frequency::new(400_000_000, 2, 2, 0, 0),
    Frequency::new(480_000_000, 1, 4, 0, 0),
];
const RATES_1: &[Frequency] = &[Frequency::new(37_500_000, 2, 31, 0, 0)];
const RATES_2: &[Frequency] = &[
    Frequency::new(266_666_667, 1, 8, 0, 0),
    Frequency::new(400_000_000, 1, 5, 0, 0),
    Frequency::new(480_000_000, 1, 4, 0, 0),
];
const RATES_3: &[Frequency] = &[
    Frequency::new(137_142_857, 5, 6, 0, 0),
    Frequency::new(200_000_000, 3, 3, 0, 0),
    Frequency::new(400_000_000, 3, 1, 0, 0),
    Frequency::new(480_000_000, 5, 1, 0, 0),
    Frequency::new(600_000_000, 2, 1, 0, 0),
];
const RATES_4: &[Frequency] = &[Frequency::new(400_000_000, 3, 1, 0, 0)];
const RATES_5: &[Frequency] = &[
    Frequency::new(213_333_333, 4, 2, 0, 0),
    Frequency::new(300_000_000, 2, 3, 0, 0),
    Frequency::new(400_000_000, 1, 5, 0, 0),
];
const RATES_6: &[Frequency] = &[
    Frequency::new(500_000_000, 6, 1, 0, 0),
    Frequency::new(600_000_000, 6, 1, 0, 0),
    Frequency::new(740_000_000, 6, 1, 0, 0),
    Frequency::new(875_000_000, 6, 1, 0, 0),
    Frequency::new(1_000_000_000, 6, 1, 0, 0),
];
const RATES_7: &[Frequency] = &[
    Frequency::new(332_500_000, 4, 1, 0, 0),
    Frequency::new(475_000_000, 4, 1, 0, 0),
    Frequency::new(575_000_000, 4, 1, 0, 0),
    Frequency::new(675_000_000, 4, 1, 0, 0),
    Frequency::new(825_000_000, 4, 1, 0, 0),
];
const RATES_8: &[Frequency] = &[
    Frequency::new(338_800_000, 5, 1, 0, 0),
    Frequency::new(484_000_000, 5, 1, 0, 0),
    Frequency::new(586_000_000, 5, 1, 0, 0),
    Frequency::new(688_000_000, 5, 1, 0, 0),
    Frequency::new(841_000_000, 5, 1, 0, 0),
];
const RATES_9: &[Frequency] = &[
    Frequency::new(40_000_000, 4, 15, 0, 0),
    Frequency::new(60_000_000, 5, 15, 0, 0),
    Frequency::new(120_000_000, 2, 9, 0, 0),
    Frequency::new(240_000_000, 1, 9, 0, 0),
];
const RATES_10: &[Frequency] = &[
    Frequency::new(56_470_588, 5, 16, 0, 0),
    Frequency::new(80_000_000, 2, 14, 0, 0),
];
const RATES_11: &[Frequency] = &[
    Frequency::new(360_280_000, 6, 1, 0, 0),
    Frequency::new(480_000_000, 6, 1, 0, 0),
    Frequency::new(630_000_000, 6, 1, 0, 0),
    Frequency::new(716_000_000, 6, 1, 0, 0),
    Frequency::new(833_000_000, 6, 1, 0, 0),
];
const RATES_12: &[Frequency] = &[Frequency::new(19_200_000, 0, 1, 0, 0)];
/// Descriptors indexed by hardware binding.
pub static CLOCKS: [Descriptor; 118] = [
    clock!(
        CAM_CC_CAM_TOP_AHB_CLK,
        Limits::NONE,
        gate(0x2_137c, Halt::Poll, false, Some(CAM_CC_SLOW_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_CAM_TOP_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_136c, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(CAM_CC_CAMNOC_DCD_XO_CLK, Limits::NONE, Kind::Unused),
    clock!(
        CAM_CC_CAMNOC_NRT_AXI_CLK,
        Limits::NONE,
        gate(
            0x2_12f8,
            Halt::Poll,
            false,
            Some(CAM_CC_CAMNOC_RT_AXI_CLK_SRC)
        )
    ),
    clock!(
        CAM_CC_CAMNOC_NRT_CRE_CLK,
        Limits::NONE,
        gate(0x2_11bc, Halt::Poll, false, Some(CAM_CC_CRE_CLK_SRC))
    ),
    clock!(
        CAM_CC_CAMNOC_NRT_IPE_NPS_CLK,
        Limits::NONE,
        gate(0x2_01b0, Halt::Poll, false, Some(CAM_CC_IPE_NPS_CLK_SRC))
    ),
    clock!(
        CAM_CC_CAMNOC_NRT_OFE_MAIN_CLK,
        Limits::NONE,
        gate(0x2_0144, Halt::Poll, false, Some(CAM_CC_OFE_CLK_SRC))
    ),
    clock!(
        CAM_CC_CAMNOC_RT_AXI_CLK,
        Limits::NONE,
        gate(
            0x2_12e4,
            Halt::Poll,
            false,
            Some(CAM_CC_CAMNOC_RT_AXI_CLK_SRC)
        )
    ),
    clock!(
        CAM_CC_CAMNOC_RT_AXI_CLK_SRC,
        VDD_0,
        root(0, 0x2_12cc, 0, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        CAM_CC_CAMNOC_RT_IFE_LITE_CLK,
        Limits::NONE,
        gate(0x2_116c, Halt::Poll, false, Some(CAM_CC_IFE_LITE_CLK_SRC))
    ),
    clock!(
        CAM_CC_CAMNOC_RT_TFE_0_MAIN_CLK,
        Limits::NONE,
        gate(0x2_1040, Halt::Poll, false, Some(CAM_CC_TFE_0_CLK_SRC))
    ),
    clock!(
        CAM_CC_CAMNOC_RT_TFE_1_MAIN_CLK,
        Limits::NONE,
        gate(0x2_10bc, Halt::Poll, false, Some(CAM_CC_TFE_1_CLK_SRC))
    ),
    clock!(
        CAM_CC_CAMNOC_RT_TFE_2_MAIN_CLK,
        Limits::NONE,
        gate(0x2_1120, Halt::Poll, false, Some(CAM_CC_TFE_2_CLK_SRC))
    ),
    clock!(
        CAM_CC_CAMNOC_XO_CLK,
        Limits::NONE,
        gate(0x2_130c, Halt::Poll, false, Some(CAM_CC_XO_CLK_SRC))
    ),
    clock!(
        CAM_CC_CCI_0_CLK,
        Limits::NONE,
        gate(0x2_1268, Halt::Poll, false, Some(CAM_CC_CCI_0_CLK_SRC))
    ),
    clock!(
        CAM_CC_CCI_0_CLK_SRC,
        VDD_1,
        root(1, 0x2_1250, 8, true, false, MUX_0, Mode::Table, RATES_1)
    ),
    clock!(
        CAM_CC_CCI_1_CLK,
        Limits::NONE,
        gate(0x2_1284, Halt::Poll, false, Some(CAM_CC_CCI_1_CLK_SRC))
    ),
    clock!(
        CAM_CC_CCI_1_CLK_SRC,
        VDD_1,
        root(2, 0x2_126c, 8, true, false, MUX_0, Mode::Table, RATES_1)
    ),
    clock!(
        CAM_CC_CCI_2_CLK,
        Limits::NONE,
        gate(0x2_12a0, Halt::Poll, false, Some(CAM_CC_CCI_2_CLK_SRC))
    ),
    clock!(
        CAM_CC_CCI_2_CLK_SRC,
        VDD_1,
        root(3, 0x2_1288, 8, true, false, MUX_0, Mode::Table, RATES_1)
    ),
    clock!(
        CAM_CC_CORE_AHB_CLK,
        Limits::NONE,
        gate(0x2_1348, Halt::Delay, false, Some(CAM_CC_SLOW_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_CPHY_RX_CLK_SRC,
        VDD_2,
        root(4, 0x2_1064, 0, true, false, MUX_0, Mode::Table, RATES_2)
    ),
    clock!(
        CAM_CC_CRE_AHB_CLK,
        Limits::NONE,
        gate(0x2_11c0, Halt::Poll, false, Some(CAM_CC_SLOW_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_CRE_CLK,
        Limits::NONE,
        gate(0x2_11b8, Halt::Poll, false, Some(CAM_CC_CRE_CLK_SRC))
    ),
    clock!(
        CAM_CC_CRE_CLK_SRC,
        VDD_3,
        root(5, 0x2_11a0, 0, true, false, MUX_0, Mode::Table, RATES_3)
    ),
    clock!(
        CAM_CC_CSI0PHYTIMER_CLK,
        Limits::NONE,
        gate(
            0x2_0018,
            Halt::Poll,
            false,
            Some(CAM_CC_CSI0PHYTIMER_CLK_SRC)
        )
    ),
    clock!(
        CAM_CC_CSI0PHYTIMER_CLK_SRC,
        VDD_4,
        root(6, 0x2_0000, 0, true, false, MUX_0, Mode::Table, RATES_4)
    ),
    clock!(
        CAM_CC_CSI1PHYTIMER_CLK,
        Limits::NONE,
        gate(
            0x2_003c,
            Halt::Poll,
            false,
            Some(CAM_CC_CSI1PHYTIMER_CLK_SRC)
        )
    ),
    clock!(
        CAM_CC_CSI1PHYTIMER_CLK_SRC,
        VDD_4,
        root(7, 0x2_0024, 0, true, false, MUX_0, Mode::Table, RATES_4)
    ),
    clock!(
        CAM_CC_CSI2PHYTIMER_CLK,
        Limits::NONE,
        gate(
            0x2_005c,
            Halt::Poll,
            false,
            Some(CAM_CC_CSI2PHYTIMER_CLK_SRC)
        )
    ),
    clock!(
        CAM_CC_CSI2PHYTIMER_CLK_SRC,
        VDD_5,
        root(8, 0x2_0044, 0, true, false, MUX_0, Mode::Table, RATES_4)
    ),
    clock!(
        CAM_CC_CSI3PHYTIMER_CLK,
        Limits::NONE,
        gate(
            0x2_007c,
            Halt::Poll,
            false,
            Some(CAM_CC_CSI3PHYTIMER_CLK_SRC)
        )
    ),
    clock!(
        CAM_CC_CSI3PHYTIMER_CLK_SRC,
        VDD_4,
        root(9, 0x2_0064, 0, true, false, MUX_0, Mode::Table, RATES_4)
    ),
    clock!(
        CAM_CC_CSI4PHYTIMER_CLK,
        Limits::NONE,
        gate(
            0x2_009c,
            Halt::Poll,
            false,
            Some(CAM_CC_CSI4PHYTIMER_CLK_SRC)
        )
    ),
    clock!(
        CAM_CC_CSI4PHYTIMER_CLK_SRC,
        VDD_5,
        root(10, 0x2_0084, 0, true, false, MUX_0, Mode::Table, RATES_4)
    ),
    clock!(
        CAM_CC_CSI5PHYTIMER_CLK,
        Limits::NONE,
        gate(
            0x2_00bc,
            Halt::Poll,
            false,
            Some(CAM_CC_CSI5PHYTIMER_CLK_SRC)
        )
    ),
    clock!(
        CAM_CC_CSI5PHYTIMER_CLK_SRC,
        VDD_4,
        root(11, 0x2_00a4, 0, true, false, MUX_0, Mode::Table, RATES_4)
    ),
    clock!(
        CAM_CC_CSID_CLK,
        Limits::NONE,
        gate(0x2_12bc, Halt::Poll, false, Some(CAM_CC_CSID_CLK_SRC))
    ),
    clock!(
        CAM_CC_CSID_CLK_SRC,
        VDD_6,
        root(12, 0x2_12a4, 0, true, false, MUX_0, Mode::Table, RATES_2)
    ),
    clock!(
        CAM_CC_CSID_CSIPHY_RX_CLK,
        Limits::NONE,
        gate(0x2_0020, Halt::Poll, false, Some(CAM_CC_CPHY_RX_CLK_SRC))
    ),
    clock!(
        CAM_CC_CSIPHY0_CLK,
        Limits::NONE,
        gate(0x2_001c, Halt::Poll, false, Some(CAM_CC_CPHY_RX_CLK_SRC))
    ),
    clock!(
        CAM_CC_CSIPHY1_CLK,
        Limits::NONE,
        gate(0x2_0040, Halt::Poll, false, Some(CAM_CC_CPHY_RX_CLK_SRC))
    ),
    clock!(
        CAM_CC_CSIPHY2_CLK,
        Limits::NONE,
        gate(0x2_0060, Halt::Poll, false, Some(CAM_CC_CPHY_RX_CLK_SRC))
    ),
    clock!(
        CAM_CC_CSIPHY3_CLK,
        Limits::NONE,
        gate(0x2_0080, Halt::Poll, false, Some(CAM_CC_CPHY_RX_CLK_SRC))
    ),
    clock!(
        CAM_CC_CSIPHY4_CLK,
        Limits::NONE,
        gate(0x2_00a0, Halt::Poll, false, Some(CAM_CC_CPHY_RX_CLK_SRC))
    ),
    clock!(
        CAM_CC_CSIPHY5_CLK,
        Limits::NONE,
        gate(0x2_00c0, Halt::Poll, false, Some(CAM_CC_CPHY_RX_CLK_SRC))
    ),
    clock!(CAM_CC_DRV_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(CAM_CC_DRV_XO_CLK, Limits::NONE, Kind::Unused),
    clock!(
        CAM_CC_FAST_AHB_CLK_SRC,
        VDD_7,
        root(13, 0x2_00dc, 0, true, false, MUX_0, Mode::Table, RATES_5)
    ),
    clock!(CAM_CC_GDSC_CLK, Limits::NONE, Kind::Unused),
    clock!(
        CAM_CC_ICP_0_AHB_CLK,
        Limits::NONE,
        gate(0x2_1248, Halt::Poll, false, Some(CAM_CC_SLOW_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_ICP_0_CLK,
        Limits::NONE,
        gate(0x2_1210, Halt::Poll, false, Some(CAM_CC_ICP_0_CLK_SRC))
    ),
    clock!(
        CAM_CC_ICP_0_CLK_SRC,
        VDD_8,
        root(14, 0x2_11f8, 0, true, false, MUX_1, Mode::Table, RATES_6)
    ),
    clock!(
        CAM_CC_ICP_1_AHB_CLK,
        Limits::NONE,
        gate(0x2_124c, Halt::Poll, false, Some(CAM_CC_SLOW_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_ICP_1_CLK,
        Limits::NONE,
        gate(0x2_1238, Halt::Poll, false, Some(CAM_CC_ICP_1_CLK_SRC))
    ),
    clock!(
        CAM_CC_ICP_1_CLK_SRC,
        VDD_8,
        root(15, 0x2_1220, 0, true, false, MUX_1, Mode::Table, RATES_6)
    ),
    clock!(
        CAM_CC_IFE_LITE_AHB_CLK,
        Limits::NONE,
        gate(0x2_119c, Halt::Poll, false, Some(CAM_CC_SLOW_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_IFE_LITE_CLK,
        Limits::NONE,
        gate(0x2_115c, Halt::Poll, false, Some(CAM_CC_IFE_LITE_CLK_SRC))
    ),
    clock!(
        CAM_CC_IFE_LITE_CLK_SRC,
        VDD_6,
        root(16, 0x2_1144, 0, true, false, MUX_0, Mode::Table, RATES_2)
    ),
    clock!(
        CAM_CC_IFE_LITE_CPHY_RX_CLK,
        Limits::NONE,
        gate(0x2_1198, Halt::Poll, false, Some(CAM_CC_CPHY_RX_CLK_SRC))
    ),
    clock!(
        CAM_CC_IFE_LITE_CSID_CLK,
        Limits::NONE,
        gate(
            0x2_1188,
            Halt::Poll,
            false,
            Some(CAM_CC_IFE_LITE_CSID_CLK_SRC)
        )
    ),
    clock!(
        CAM_CC_IFE_LITE_CSID_CLK_SRC,
        VDD_6,
        root(17, 0x2_1170, 0, true, false, MUX_0, Mode::Table, RATES_2)
    ),
    clock!(
        CAM_CC_IPE_NPS_AHB_CLK,
        Limits::NONE,
        gate(0x2_01cc, Halt::Poll, false, Some(CAM_CC_SLOW_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_IPE_NPS_CLK,
        Limits::NONE,
        gate(0x2_01a0, Halt::Poll, false, Some(CAM_CC_IPE_NPS_CLK_SRC))
    ),
    clock!(
        CAM_CC_IPE_NPS_CLK_SRC,
        VDD_9,
        root(18, 0x2_0188, 0, true, false, MUX_2, Mode::Table, RATES_7)
    ),
    clock!(
        CAM_CC_IPE_NPS_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_01d0, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_IPE_PPS_CLK,
        Limits::NONE,
        gate(0x2_01b4, Halt::Poll, false, Some(CAM_CC_IPE_NPS_CLK_SRC))
    ),
    clock!(
        CAM_CC_IPE_PPS_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_01d4, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_JPEG_CLK,
        Limits::NONE,
        gate(0x2_11dc, Halt::Poll, false, Some(CAM_CC_JPEG_CLK_SRC))
    ),
    clock!(
        CAM_CC_JPEG_CLK_SRC,
        VDD_10,
        root(19, 0x2_11c4, 0, true, false, MUX_0, Mode::Table, RATES_3)
    ),
    clock!(
        CAM_CC_OFE_AHB_CLK,
        Limits::NONE,
        gate(0x2_0118, Halt::Poll, false, Some(CAM_CC_SLOW_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_OFE_ANCHOR_CLK,
        Limits::NONE,
        gate(0x2_0148, Halt::Poll, false, Some(CAM_CC_OFE_CLK_SRC))
    ),
    clock!(
        CAM_CC_OFE_ANCHOR_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_00f8, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_OFE_CLK_SRC,
        VDD_11,
        root(20, 0x2_011c, 0, true, false, MUX_3, Mode::Table, RATES_8)
    ),
    clock!(
        CAM_CC_OFE_HDR_CLK,
        Limits::NONE,
        gate(0x2_0158, Halt::Poll, false, Some(CAM_CC_OFE_CLK_SRC))
    ),
    clock!(
        CAM_CC_OFE_HDR_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_00fc, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_OFE_MAIN_CLK,
        Limits::NONE,
        gate(0x2_0134, Halt::Poll, false, Some(CAM_CC_OFE_CLK_SRC))
    ),
    clock!(
        CAM_CC_OFE_MAIN_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_00f4, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_PLL0,
        VDD_12,
        pll(
            0x0,
            None,
            Layout::Taycan(Some(&TRIM_0)),
            true,
            1_200_000_000
        )
    ),
    clock!(CAM_CC_PLL0_OUT_EVEN, Limits::NONE, post(CAM_CC_PLL0, 2)),
    clock!(CAM_CC_PLL0_OUT_ODD, Limits::NONE, post(CAM_CC_PLL0, 3)),
    clock!(
        CAM_CC_PLL1,
        VDD_12,
        pll(
            0x1000,
            None,
            Layout::Taycan(Some(&TRIM_1)),
            true,
            665_000_000
        )
    ),
    clock!(CAM_CC_PLL1_OUT_EVEN, Limits::NONE, post(CAM_CC_PLL1, 2)),
    clock!(
        CAM_CC_PLL2,
        VDD_12,
        pll(
            0x2000,
            None,
            Layout::Taycan(Some(&TRIM_2)),
            true,
            677_600_000
        )
    ),
    clock!(CAM_CC_PLL2_OUT_EVEN, Limits::NONE, post(CAM_CC_PLL2, 2)),
    clock!(
        CAM_CC_PLL3,
        VDD_12,
        pll(
            0x3000,
            None,
            Layout::Taycan(Some(&TRIM_3)),
            false,
            720_560_000
        )
    ),
    clock!(CAM_CC_PLL3_OUT_EVEN, Limits::NONE, post(CAM_CC_PLL3, 2)),
    clock!(
        CAM_CC_PLL4,
        VDD_12,
        pll(
            0x4000,
            None,
            Layout::Taycan(Some(&TRIM_3)),
            false,
            720_560_000
        )
    ),
    clock!(CAM_CC_PLL4_OUT_EVEN, Limits::NONE, post(CAM_CC_PLL4, 2)),
    clock!(
        CAM_CC_PLL5,
        VDD_12,
        pll(
            0x5000,
            None,
            Layout::Taycan(Some(&TRIM_3)),
            false,
            720_560_000
        )
    ),
    clock!(CAM_CC_PLL5_OUT_EVEN, Limits::NONE, post(CAM_CC_PLL5, 2)),
    clock!(
        CAM_CC_PLL6,
        VDD_12,
        pll(
            0x6000,
            None,
            Layout::Taycan(Some(&TRIM_4)),
            true,
            960_000_000
        )
    ),
    clock!(CAM_CC_PLL6_OUT_EVEN, Limits::NONE, post(CAM_CC_PLL6, 2)),
    clock!(CAM_CC_PLL6_OUT_ODD, Limits::NONE, post(CAM_CC_PLL6, 3)),
    clock!(
        CAM_CC_PLL7,
        VDD_12,
        pll(
            0x7000,
            None,
            Layout::Taycan(Some(&TRIM_5)),
            true,
            1_000_000_000
        )
    ),
    clock!(CAM_CC_PLL7_OUT_EVEN, Limits::NONE, post(CAM_CC_PLL7, 2)),
    clock!(
        CAM_CC_QDSS_DEBUG_CLK,
        Limits::NONE,
        gate(0x2_132c, Halt::Poll, false, Some(CAM_CC_QDSS_DEBUG_CLK_SRC))
    ),
    clock!(
        CAM_CC_QDSS_DEBUG_CLK_SRC,
        VDD_13,
        root(21, 0x2_1314, 0, true, false, MUX_0, Mode::Table, RATES_9)
    ),
    clock!(
        CAM_CC_QDSS_DEBUG_XO_CLK,
        Limits::NONE,
        gate(0x2_1330, Halt::Poll, false, Some(CAM_CC_XO_CLK_SRC))
    ),
    clock!(CAM_CC_SLEEP_CLK, Limits::NONE, Kind::Unused),
    clock!(
        CAM_CC_SLOW_AHB_CLK_SRC,
        VDD_14,
        root(22, 0x2_0100, 0, true, false, MUX_0, Mode::Table, RATES_10)
    ),
    clock!(
        CAM_CC_TFE_0_BAYER_CLK,
        Limits::NONE,
        gate(0x2_1044, Halt::Poll, false, Some(CAM_CC_TFE_0_CLK_SRC))
    ),
    clock!(
        CAM_CC_TFE_0_BAYER_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_1060, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_TFE_0_CLK_SRC,
        VDD_15,
        root(23, 0x2_1018, 0, true, false, MUX_4, Mode::Table, RATES_11)
    ),
    clock!(
        CAM_CC_TFE_0_MAIN_CLK,
        Limits::NONE,
        gate(0x2_1030, Halt::Poll, false, Some(CAM_CC_TFE_0_CLK_SRC))
    ),
    clock!(
        CAM_CC_TFE_0_MAIN_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_105c, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_TFE_1_BAYER_CLK,
        Limits::NONE,
        gate(0x2_10c0, Halt::Poll, false, Some(CAM_CC_TFE_1_CLK_SRC))
    ),
    clock!(
        CAM_CC_TFE_1_BAYER_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_10dc, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_TFE_1_CLK_SRC,
        VDD_15,
        root(24, 0x2_1094, 0, true, false, MUX_5, Mode::Table, RATES_11)
    ),
    clock!(
        CAM_CC_TFE_1_MAIN_CLK,
        Limits::NONE,
        gate(0x2_10ac, Halt::Poll, false, Some(CAM_CC_TFE_1_CLK_SRC))
    ),
    clock!(
        CAM_CC_TFE_1_MAIN_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_10d8, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_TFE_2_BAYER_CLK,
        Limits::NONE,
        gate(0x2_1124, Halt::Poll, false, Some(CAM_CC_TFE_2_CLK_SRC))
    ),
    clock!(
        CAM_CC_TFE_2_BAYER_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_1140, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_TFE_2_CLK_SRC,
        VDD_15,
        root(25, 0x2_10f8, 0, true, false, MUX_6, Mode::Table, RATES_11)
    ),
    clock!(
        CAM_CC_TFE_2_MAIN_CLK,
        Limits::NONE,
        gate(0x2_1110, Halt::Poll, false, Some(CAM_CC_TFE_2_CLK_SRC))
    ),
    clock!(
        CAM_CC_TFE_2_MAIN_FAST_AHB_CLK,
        Limits::NONE,
        gate(0x2_113c, Halt::Poll, false, Some(CAM_CC_FAST_AHB_CLK_SRC))
    ),
    clock!(
        CAM_CC_TRACENOC_TPDM_1_CMB_CLK,
        Limits::NONE,
        gate(0x2_1394, Halt::Poll, false, Some(CAM_CC_XO_CLK_SRC))
    ),
    clock!(
        CAM_CC_XO_CLK_SRC,
        VDD_16,
        root(26, 0x2_134c, 0, true, false, MUX_7, Mode::Table, RATES_12)
    ),
];
/// Block resets.
pub mod reset {
    /// drv bcr.
    pub const CAM_CC_DRV_BCR: u16 = 0;
    /// icp bcr.
    pub const CAM_CC_ICP_BCR: u16 = 1;
    /// ipe 0 bcr.
    pub const CAM_CC_IPE_0_BCR: u16 = 2;
    /// ofe bcr.
    pub const CAM_CC_OFE_BCR: u16 = 3;
    /// qdss debug bcr.
    pub const CAM_CC_QDSS_DEBUG_BCR: u16 = 4;
    /// tfe 0 bcr.
    pub const CAM_CC_TFE_0_BCR: u16 = 5;
    /// tfe 1 bcr.
    pub const CAM_CC_TFE_1_BCR: u16 = 6;
    /// tfe 2 bcr.
    pub const CAM_CC_TFE_2_BCR: u16 = 7;
}
/// Reset registers in binding order.
pub const RESETS: [usize; 8] = [
    0x2_138c, 0x2_11f4, 0x2_0170, 0x2_00c4, 0x2_1310, 0x2_1000, 0x2_107c, 0x2_10e0,
];
/// Controller facts outside the descriptors.
pub(crate) const PROFILE: Profile = Profile {
    clocks: &CLOCKS,
    resets: &RESETS,
    ares: &[],
    votes: 0,
    probe: &[
        Poke {
            offset: 0x2_1308,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x2_1398,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x2_1390,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x2_1364,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x2_1368,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x2_12f4,
            mask: u32::MAX,
            value: 0xc1,
        },
    ],
    mem: &[],
    kept: &[],
    crm: &[
        CAM_CC_CAMNOC_RT_AXI_CLK_SRC,
        CAM_CC_CPHY_RX_CLK_SRC,
        CAM_CC_CSID_CLK,
        CAM_CC_CSID_CLK_SRC,
        CAM_CC_PLL3,
        CAM_CC_PLL3_OUT_EVEN,
        CAM_CC_PLL4,
        CAM_CC_PLL4_OUT_EVEN,
        CAM_CC_PLL5,
        CAM_CC_PLL5_OUT_EVEN,
        CAM_CC_TFE_0_CLK_SRC,
        CAM_CC_TFE_1_CLK_SRC,
        CAM_CC_TFE_2_CLK_SRC,
    ],
    window: 0x8_0000,
    canoe: true,
};
