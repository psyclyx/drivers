// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/dispcc-canoe.c, vdd-level.h and
// include/dt-bindings/clock/qcom,dispcc-canoe.h.
// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
//! Canoe display clock controller.
use super::{Poke, Profile, clock, divider, gate, hole, pll, root};
use crate::tree::{
    Descriptor, Frequency, Halt, Input, Kind, Layout, Limits, Mode, Mux, Rail, Source, Trim,
};
/// esync0 clk.
pub const DISP_CC_ESYNC0_CLK: u16 = 0;
/// esync0 clk src.
pub const DISP_CC_ESYNC0_CLK_SRC: u16 = 1;
/// esync1 clk.
pub const DISP_CC_ESYNC1_CLK: u16 = 2;
/// esync1 clk src.
pub const DISP_CC_ESYNC1_CLK_SRC: u16 = 3;
/// mdss accu shift clk.
pub const DISP_CC_MDSS_ACCU_SHIFT_CLK: u16 = 4;
/// mdss ahb1 clk.
pub const DISP_CC_MDSS_AHB1_CLK: u16 = 5;
/// mdss ahb clk.
pub const DISP_CC_MDSS_AHB_CLK: u16 = 6;
/// mdss ahb clk src.
pub const DISP_CC_MDSS_AHB_CLK_SRC: u16 = 7;
/// mdss ahb swi clk.
pub const DISP_CC_MDSS_AHB_SWI_CLK: u16 = 8;
/// mdss ahb swi div clk src.
pub const DISP_CC_MDSS_AHB_SWI_DIV_CLK_SRC: u16 = 9;
/// mdss byte0 clk.
pub const DISP_CC_MDSS_BYTE0_CLK: u16 = 10;
/// mdss byte0 clk src.
pub const DISP_CC_MDSS_BYTE0_CLK_SRC: u16 = 11;
/// mdss byte0 div clk src.
pub const DISP_CC_MDSS_BYTE0_DIV_CLK_SRC: u16 = 12;
/// mdss byte0 intf clk.
pub const DISP_CC_MDSS_BYTE0_INTF_CLK: u16 = 13;
/// mdss byte1 clk.
pub const DISP_CC_MDSS_BYTE1_CLK: u16 = 14;
/// mdss byte1 clk src.
pub const DISP_CC_MDSS_BYTE1_CLK_SRC: u16 = 15;
/// mdss byte1 div clk src.
pub const DISP_CC_MDSS_BYTE1_DIV_CLK_SRC: u16 = 16;
/// mdss byte1 intf clk.
pub const DISP_CC_MDSS_BYTE1_INTF_CLK: u16 = 17;
/// mdss dptx0 aux clk.
pub const DISP_CC_MDSS_DPTX0_AUX_CLK: u16 = 18;
/// mdss dptx0 aux clk src.
pub const DISP_CC_MDSS_DPTX0_AUX_CLK_SRC: u16 = 19;
/// mdss dptx0 crypto clk.
pub const DISP_CC_MDSS_DPTX0_CRYPTO_CLK: u16 = 20;
/// mdss dptx0 link clk.
pub const DISP_CC_MDSS_DPTX0_LINK_CLK: u16 = 21;
/// mdss dptx0 link clk src.
pub const DISP_CC_MDSS_DPTX0_LINK_CLK_SRC: u16 = 22;
/// mdss dptx0 link div clk src.
pub const DISP_CC_MDSS_DPTX0_LINK_DIV_CLK_SRC: u16 = 23;
/// mdss dptx0 link intf clk.
pub const DISP_CC_MDSS_DPTX0_LINK_INTF_CLK: u16 = 24;
/// mdss dptx0 pixel0 clk.
pub const DISP_CC_MDSS_DPTX0_PIXEL0_CLK: u16 = 25;
/// mdss dptx0 pixel0 clk src.
pub const DISP_CC_MDSS_DPTX0_PIXEL0_CLK_SRC: u16 = 26;
/// mdss dptx0 pixel1 clk.
pub const DISP_CC_MDSS_DPTX0_PIXEL1_CLK: u16 = 27;
/// mdss dptx0 pixel1 clk src.
pub const DISP_CC_MDSS_DPTX0_PIXEL1_CLK_SRC: u16 = 28;
/// mdss dptx0 usb router link intf clk.
pub const DISP_CC_MDSS_DPTX0_USB_ROUTER_LINK_INTF_CLK: u16 = 29;
/// mdss dptx1 aux clk.
pub const DISP_CC_MDSS_DPTX1_AUX_CLK: u16 = 30;
/// mdss dptx1 aux clk src.
pub const DISP_CC_MDSS_DPTX1_AUX_CLK_SRC: u16 = 31;
/// mdss dptx1 crypto clk.
pub const DISP_CC_MDSS_DPTX1_CRYPTO_CLK: u16 = 32;
/// mdss dptx1 link clk.
pub const DISP_CC_MDSS_DPTX1_LINK_CLK: u16 = 33;
/// mdss dptx1 link clk src.
pub const DISP_CC_MDSS_DPTX1_LINK_CLK_SRC: u16 = 34;
/// mdss dptx1 link div clk src.
pub const DISP_CC_MDSS_DPTX1_LINK_DIV_CLK_SRC: u16 = 35;
/// mdss dptx1 link intf clk.
pub const DISP_CC_MDSS_DPTX1_LINK_INTF_CLK: u16 = 36;
/// mdss dptx1 pixel0 clk.
pub const DISP_CC_MDSS_DPTX1_PIXEL0_CLK: u16 = 37;
/// mdss dptx1 pixel0 clk src.
pub const DISP_CC_MDSS_DPTX1_PIXEL0_CLK_SRC: u16 = 38;
/// mdss dptx1 pixel1 clk.
pub const DISP_CC_MDSS_DPTX1_PIXEL1_CLK: u16 = 39;
/// mdss dptx1 pixel1 clk src.
pub const DISP_CC_MDSS_DPTX1_PIXEL1_CLK_SRC: u16 = 40;
/// mdss dptx1 usb router link intf clk.
pub const DISP_CC_MDSS_DPTX1_USB_ROUTER_LINK_INTF_CLK: u16 = 41;
/// mdss dptx2 aux clk.
pub const DISP_CC_MDSS_DPTX2_AUX_CLK: u16 = 42;
/// mdss dptx2 aux clk src.
pub const DISP_CC_MDSS_DPTX2_AUX_CLK_SRC: u16 = 43;
/// mdss dptx2 crypto clk.
pub const DISP_CC_MDSS_DPTX2_CRYPTO_CLK: u16 = 44;
/// mdss dptx2 link clk.
pub const DISP_CC_MDSS_DPTX2_LINK_CLK: u16 = 45;
/// mdss dptx2 link clk src.
pub const DISP_CC_MDSS_DPTX2_LINK_CLK_SRC: u16 = 46;
/// mdss dptx2 link div clk src.
pub const DISP_CC_MDSS_DPTX2_LINK_DIV_CLK_SRC: u16 = 47;
/// mdss dptx2 link intf clk.
pub const DISP_CC_MDSS_DPTX2_LINK_INTF_CLK: u16 = 48;
/// mdss dptx2 pixel0 clk.
pub const DISP_CC_MDSS_DPTX2_PIXEL0_CLK: u16 = 49;
/// mdss dptx2 pixel0 clk src.
pub const DISP_CC_MDSS_DPTX2_PIXEL0_CLK_SRC: u16 = 50;
/// mdss dptx2 pixel1 clk.
pub const DISP_CC_MDSS_DPTX2_PIXEL1_CLK: u16 = 51;
/// mdss dptx2 pixel1 clk src.
pub const DISP_CC_MDSS_DPTX2_PIXEL1_CLK_SRC: u16 = 52;
/// mdss dptx3 aux clk.
pub const DISP_CC_MDSS_DPTX3_AUX_CLK: u16 = 53;
/// mdss dptx3 aux clk src.
pub const DISP_CC_MDSS_DPTX3_AUX_CLK_SRC: u16 = 54;
/// mdss dptx3 crypto clk.
pub const DISP_CC_MDSS_DPTX3_CRYPTO_CLK: u16 = 55;
/// mdss dptx3 link clk.
pub const DISP_CC_MDSS_DPTX3_LINK_CLK: u16 = 56;
/// mdss dptx3 link clk src.
pub const DISP_CC_MDSS_DPTX3_LINK_CLK_SRC: u16 = 57;
/// mdss dptx3 link div clk src.
pub const DISP_CC_MDSS_DPTX3_LINK_DIV_CLK_SRC: u16 = 58;
/// mdss dptx3 link intf clk.
pub const DISP_CC_MDSS_DPTX3_LINK_INTF_CLK: u16 = 59;
/// mdss dptx3 pixel0 clk.
pub const DISP_CC_MDSS_DPTX3_PIXEL0_CLK: u16 = 60;
/// mdss dptx3 pixel0 clk src.
pub const DISP_CC_MDSS_DPTX3_PIXEL0_CLK_SRC: u16 = 61;
/// mdss esc0 clk.
pub const DISP_CC_MDSS_ESC0_CLK: u16 = 62;
/// mdss esc0 clk src.
pub const DISP_CC_MDSS_ESC0_CLK_SRC: u16 = 63;
/// mdss esc1 clk.
pub const DISP_CC_MDSS_ESC1_CLK: u16 = 64;
/// mdss esc1 clk src.
pub const DISP_CC_MDSS_ESC1_CLK_SRC: u16 = 65;
/// mdss mdp1 clk.
pub const DISP_CC_MDSS_MDP1_CLK: u16 = 66;
/// mdss mdp clk.
pub const DISP_CC_MDSS_MDP_CLK: u16 = 67;
/// mdss mdp clk src.
pub const DISP_CC_MDSS_MDP_CLK_SRC: u16 = 68;
/// mdss mdp lut1 clk.
pub const DISP_CC_MDSS_MDP_LUT1_CLK: u16 = 69;
/// mdss mdp lut clk.
pub const DISP_CC_MDSS_MDP_LUT_CLK: u16 = 70;
/// mdss mdp ss ip clk.
pub const DISP_CC_MDSS_MDP_SS_IP_CLK: u16 = 71;
/// mdss non gdsc ahb clk.
pub const DISP_CC_MDSS_NON_GDSC_AHB_CLK: u16 = 72;
/// mdss pclk0 clk.
pub const DISP_CC_MDSS_PCLK0_CLK: u16 = 73;
/// mdss pclk0 clk src.
pub const DISP_CC_MDSS_PCLK0_CLK_SRC: u16 = 74;
/// mdss pclk1 clk.
pub const DISP_CC_MDSS_PCLK1_CLK: u16 = 75;
/// mdss pclk1 clk src.
pub const DISP_CC_MDSS_PCLK1_CLK_SRC: u16 = 76;
/// mdss pclk2 clk.
pub const DISP_CC_MDSS_PCLK2_CLK: u16 = 77;
/// mdss pclk2 clk src.
pub const DISP_CC_MDSS_PCLK2_CLK_SRC: u16 = 78;
/// mdss rscc ahb clk (always on or unassigned).
pub const DISP_CC_MDSS_RSCC_AHB_CLK: u16 = 79;
/// mdss rscc vsync clk (always on or unassigned).
pub const DISP_CC_MDSS_RSCC_VSYNC_CLK: u16 = 80;
/// mdss vsync1 clk.
pub const DISP_CC_MDSS_VSYNC1_CLK: u16 = 81;
/// mdss vsync clk.
pub const DISP_CC_MDSS_VSYNC_CLK: u16 = 82;
/// mdss vsync clk src.
pub const DISP_CC_MDSS_VSYNC_CLK_SRC: u16 = 83;
/// pll0.
pub const DISP_CC_PLL0: u16 = 86;
/// pll1.
pub const DISP_CC_PLL1: u16 = 87;
/// sleep clk (always on or unassigned).
pub const DISP_CC_SLEEP_CLK: u16 = 89;
/// xo clk (always on or unassigned).
pub const DISP_CC_XO_CLK: u16 = 90;
const VDD_0: Limits = Limits::new(
    Rail::Mx,
    &[(375_000_000, 16), (480_000_000, 128), (625_000_000, 192)],
);
const VDD_1: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (100_000_000, 56),
        (120_000_000, 64),
        (165_000_000, 128),
        (200_000_000, 192),
        (233_333_333, 256),
        (261_666_667, 320),
        (283_333_333, 384),
    ],
);
const VDD_2: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (187_500_000, 56),
        (250_000_000, 64),
        (312_500_000, 128),
        (358_000_000, 192),
    ],
)
.with(&[Rail::Mx]);
const VDD_3: Limits = Limits::new(Rail::Mmcx, &[(19_200_000, 56)]);
const VDD_4: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (19_200_000, 56),
        (270_000_000, 64),
        (540_000_000, 128),
        (810_000_000, 256),
    ],
)
.with(&[Rail::Mx]);
const VDD_5: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (19_200_000, 56),
        (337_500_000, 64),
        (405_405_405, 192),
        (675_000_000, 256),
    ],
)
.with(&[Rail::Mx]);
const VDD_6: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (19_200_000, 56),
        (270_000_000, 64),
        (540_000_000, 128),
        (810_000_000, 256),
    ],
);
const VDD_7: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (19_200_000, 56),
        (337_500_000, 64),
        (405_405_405, 192),
        (675_000_000, 256),
    ],
);
const VDD_8: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (19_200_000, 56),
        (270_000_000, 64),
        (540_000_000, 128),
        (594_000_000, 192),
        (810_000_000, 256),
    ],
);
const VDD_9: Limits = Limits::new(Rail::Mmcx, &[(19_200_000, 56)]).with(&[Rail::Mx]);
const VDD_10: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (156_000_000, 56),
        (207_000_000, 64),
        (337_000_000, 128),
        (417_000_000, 192),
        (532_000_000, 256),
        (600_000_000, 320),
        (650_000_000, 384),
    ],
)
.with(&[Rail::Mx]);
const VDD_11: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (300_000_000, 56),
        (360_000_000, 64),
        (480_000_000, 128),
        (625_000_000, 192),
    ],
)
.with(&[Rail::Mx]);
const VDD_12: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (300_000_000, 56),
        (360_000_000, 64),
        (480_000_000, 128),
        (625_000_000, 192),
    ],
);
const VDD_13: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (621_000_000, 52),
        (700_000_000, 64),
        (1_066_000_000, 128),
        (1_600_000_000, 192),
        (2_000_000_000, 256),
        (2_500_000_000, 384),
    ],
);
const TRIM_0: Trim = Trim {
    l: 0xd,
    cal: 0x48,
    alpha: 0x6492,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x8, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: false,
    boost: false,
};
const TRIM_1: Trim = Trim {
    l: 0xf,
    cal: 0x48,
    alpha: 0xa000,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x8, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: true,
    boost: false,
};
const MUX_0: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Input(Input::Dsi)),
    Mux(2, Source::Input(Input::DispPll2)),
    Mux(3, Source::Input(Input::Dsi1)),
];
const MUX_1: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(4, Source::Local(DISP_CC_PLL1)),
    Mux(6, Source::Local(DISP_CC_PLL1)),
];
const MUX_2: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Input(Input::Dsi)),
    Mux(2, Source::Input(Input::Byte)),
    Mux(3, Source::Input(Input::Dsi1)),
    Mux(4, Source::Input(Input::Byte1)),
];
const MUX_3: &[Mux] = &[Mux(0, Source::Input(Input::Xo))];
const MUX_4: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Input(Input::DpLink(0))),
    Mux(2, Source::Input(Input::DpLink(1))),
    Mux(3, Source::Input(Input::DpLink(2))),
    Mux(4, Source::Input(Input::DpLink(3))),
];
const MUX_5: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Input(Input::DpLink(0))),
    Mux(2, Source::Input(Input::DpVco(0))),
    Mux(3, Source::Input(Input::DpVco(3))),
    Mux(4, Source::Input(Input::DpVco(1))),
    Mux(6, Source::Input(Input::DpVco(2))),
];
const MUX_6: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(2, Source::Input(Input::DpLink(1))),
    Mux(3, Source::Input(Input::DpLink(2))),
    Mux(4, Source::Input(Input::DpLink(3))),
];
const MUX_7: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(3, Source::Input(Input::DpVco(3))),
    Mux(4, Source::Input(Input::DpVco(1))),
    Mux(6, Source::Input(Input::DpVco(2))),
];
const MUX_8: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(2, Source::Input(Input::Byte)),
    Mux(4, Source::Input(Input::Byte1)),
];
const MUX_9: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(DISP_CC_PLL0)),
    Mux(4, Source::Local(DISP_CC_PLL1)),
    Mux(6, Source::Local(DISP_CC_PLL1)),
];
const RATES_0: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(100_000_000, 6, 5, 0, 0),
    Frequency::new(120_000_000, 6, 5, 0, 0),
    Frequency::new(165_000_000, 6, 5, 0, 0),
    Frequency::new(200_000_000, 6, 5, 0, 0),
    Frequency::new(233_333_333, 6, 5, 0, 0),
    Frequency::new(261_666_667, 6, 5, 0, 0),
    Frequency::new(283_333_333, 6, 5, 0, 0),
];
const RATES_1: &[Frequency] = &[Frequency::new(19_200_000, 0, 1, 0, 0)];
const RATES_2: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(85_714_286, 1, 5, 0, 0),
    Frequency::new(100_000_000, 1, 5, 0, 0),
    Frequency::new(156_000_000, 1, 5, 0, 0),
    Frequency::new(207_000_000, 1, 5, 0, 0),
    Frequency::new(337_000_000, 1, 5, 0, 0),
    Frequency::new(417_000_000, 1, 5, 0, 0),
    Frequency::new(532_000_000, 1, 5, 0, 0),
    Frequency::new(600_000_000, 1, 5, 0, 0),
    Frequency::new(650_000_000, 1, 5, 0, 0),
];
/// Descriptors indexed by hardware binding.
pub static CLOCKS: [Descriptor; 91] = [
    clock!(
        DISP_CC_ESYNC0_CLK,
        Limits::NONE,
        gate(0x80cc, Halt::Poll, false, Some(DISP_CC_ESYNC0_CLK_SRC))
    ),
    clock!(
        DISP_CC_ESYNC0_CLK_SRC,
        VDD_0,
        root(0, 0x80d4, 16, false, false, MUX_0, Mode::Pixel, &[])
    ),
    clock!(
        DISP_CC_ESYNC1_CLK,
        Limits::NONE,
        gate(0x80d0, Halt::Poll, false, Some(DISP_CC_ESYNC1_CLK_SRC))
    ),
    clock!(
        DISP_CC_ESYNC1_CLK_SRC,
        VDD_0,
        root(1, 0x80ec, 16, false, false, MUX_0, Mode::Pixel, &[])
    ),
    clock!(
        DISP_CC_MDSS_ACCU_SHIFT_CLK,
        Limits::NONE,
        gate(0xe060, Halt::Voted, false, None)
    ),
    clock!(
        DISP_CC_MDSS_AHB1_CLK,
        Limits::NONE,
        gate(0xa028, Halt::Poll, false, Some(DISP_CC_MDSS_AHB_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_AHB_CLK,
        Limits::NONE,
        gate(0x80c4, Halt::Poll, false, Some(DISP_CC_MDSS_AHB_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_AHB_CLK_SRC,
        VDD_1,
        root(2, 0x8378, 0, true, false, MUX_1, Mode::Table, RATES_0)
    ),
    clock!(
        DISP_CC_MDSS_AHB_SWI_CLK,
        Limits::NONE,
        gate(
            0x80c0,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_AHB_SWI_DIV_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_AHB_SWI_DIV_CLK_SRC,
        Limits::NONE,
        divider(0x8374, DISP_CC_MDSS_AHB_CLK_SRC, true)
    ),
    clock!(
        DISP_CC_MDSS_BYTE0_CLK,
        Limits::NONE,
        gate(0x8044, Halt::Poll, false, Some(DISP_CC_MDSS_BYTE0_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_BYTE0_CLK_SRC,
        VDD_2,
        root(3, 0x8194, 0, false, false, MUX_2, Mode::Byte, &[])
    ),
    clock!(
        DISP_CC_MDSS_BYTE0_DIV_CLK_SRC,
        Limits::NONE,
        divider(0x81ac, DISP_CC_MDSS_BYTE0_CLK_SRC, false)
    ),
    clock!(
        DISP_CC_MDSS_BYTE0_INTF_CLK,
        Limits::NONE,
        gate(
            0x8048,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_BYTE0_DIV_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_BYTE1_CLK,
        Limits::NONE,
        gate(0x804c, Halt::Poll, false, Some(DISP_CC_MDSS_BYTE1_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_BYTE1_CLK_SRC,
        VDD_2,
        root(4, 0x81b0, 0, false, false, MUX_2, Mode::Byte, &[])
    ),
    clock!(
        DISP_CC_MDSS_BYTE1_DIV_CLK_SRC,
        Limits::NONE,
        divider(0x81c8, DISP_CC_MDSS_BYTE1_CLK_SRC, false)
    ),
    clock!(
        DISP_CC_MDSS_BYTE1_INTF_CLK,
        Limits::NONE,
        gate(
            0x8050,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_BYTE1_DIV_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_AUX_CLK,
        Limits::NONE,
        gate(
            0x8074,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX0_AUX_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_AUX_CLK_SRC,
        VDD_3,
        root(5, 0x8248, 0, false, false, MUX_3, Mode::Table, RATES_1)
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_CRYPTO_CLK,
        Limits::NONE,
        gate(
            0x8068,
            Halt::Voted,
            false,
            Some(DISP_CC_MDSS_DPTX0_LINK_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_LINK_CLK,
        Limits::NONE,
        gate(
            0x805c,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX0_LINK_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_LINK_CLK_SRC,
        VDD_4,
        root(6, 0x81fc, 0, false, false, MUX_4, Mode::Byte, &[])
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_LINK_DIV_CLK_SRC,
        Limits::NONE,
        divider(0x8214, DISP_CC_MDSS_DPTX0_LINK_CLK_SRC, true)
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_LINK_INTF_CLK,
        Limits::NONE,
        gate(
            0x8064,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX0_LINK_DIV_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_PIXEL0_CLK,
        Limits::NONE,
        gate(
            0x806c,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX0_PIXEL0_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_PIXEL0_CLK_SRC,
        VDD_5,
        root(7, 0x8218, 16, false, false, MUX_5, Mode::Dp, &[])
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_PIXEL1_CLK,
        Limits::NONE,
        gate(
            0x8070,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX0_PIXEL1_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_PIXEL1_CLK_SRC,
        VDD_5,
        root(8, 0x8230, 16, false, false, MUX_5, Mode::Dp, &[])
    ),
    clock!(
        DISP_CC_MDSS_DPTX0_USB_ROUTER_LINK_INTF_CLK,
        Limits::NONE,
        gate(
            0x8060,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX0_LINK_DIV_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_AUX_CLK,
        Limits::NONE,
        gate(
            0x8090,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX1_AUX_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_AUX_CLK_SRC,
        VDD_3,
        root(9, 0x82ac, 0, false, false, MUX_3, Mode::Table, RATES_1)
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_CRYPTO_CLK,
        Limits::NONE,
        gate(
            0x808c,
            Halt::Voted,
            false,
            Some(DISP_CC_MDSS_DPTX1_LINK_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_LINK_CLK,
        Limits::NONE,
        gate(
            0x8080,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX1_LINK_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_LINK_CLK_SRC,
        VDD_6,
        root(10, 0x8290, 0, false, false, MUX_6, Mode::Byte, &[])
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_LINK_DIV_CLK_SRC,
        Limits::NONE,
        divider(0x82a8, DISP_CC_MDSS_DPTX1_LINK_CLK_SRC, true)
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_LINK_INTF_CLK,
        Limits::NONE,
        gate(
            0x8088,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX1_LINK_DIV_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_PIXEL0_CLK,
        Limits::NONE,
        gate(
            0x8078,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX1_PIXEL0_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_PIXEL0_CLK_SRC,
        VDD_7,
        root(11, 0x8260, 16, false, false, MUX_7, Mode::Dp, &[])
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_PIXEL1_CLK,
        Limits::NONE,
        gate(
            0x807c,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX1_PIXEL1_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_PIXEL1_CLK_SRC,
        VDD_7,
        root(12, 0x8278, 16, false, false, MUX_7, Mode::Dp, &[])
    ),
    clock!(
        DISP_CC_MDSS_DPTX1_USB_ROUTER_LINK_INTF_CLK,
        Limits::NONE,
        gate(
            0x8084,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX1_LINK_DIV_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX2_AUX_CLK,
        Limits::NONE,
        gate(
            0x80a8,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX2_AUX_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX2_AUX_CLK_SRC,
        VDD_3,
        root(13, 0x8310, 0, false, false, MUX_3, Mode::Table, RATES_1)
    ),
    clock!(
        DISP_CC_MDSS_DPTX2_CRYPTO_CLK,
        Limits::NONE,
        gate(
            0x80a4,
            Halt::Voted,
            false,
            Some(DISP_CC_MDSS_DPTX2_LINK_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX2_LINK_CLK,
        Limits::NONE,
        gate(
            0x809c,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX2_LINK_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX2_LINK_CLK_SRC,
        VDD_6,
        root(14, 0x82c4, 0, false, false, MUX_6, Mode::Byte, &[])
    ),
    clock!(
        DISP_CC_MDSS_DPTX2_LINK_DIV_CLK_SRC,
        Limits::NONE,
        divider(0x82dc, DISP_CC_MDSS_DPTX2_LINK_CLK_SRC, true)
    ),
    clock!(
        DISP_CC_MDSS_DPTX2_LINK_INTF_CLK,
        Limits::NONE,
        gate(
            0x80a0,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX2_LINK_DIV_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX2_PIXEL0_CLK,
        Limits::NONE,
        gate(
            0x8094,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX2_PIXEL0_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX2_PIXEL0_CLK_SRC,
        VDD_7,
        root(15, 0x82e0, 16, false, false, MUX_7, Mode::Dp, &[])
    ),
    clock!(
        DISP_CC_MDSS_DPTX2_PIXEL1_CLK,
        Limits::NONE,
        gate(
            0x8098,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX2_PIXEL1_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX2_PIXEL1_CLK_SRC,
        VDD_7,
        root(16, 0x82f8, 16, false, false, MUX_7, Mode::Dp, &[])
    ),
    clock!(
        DISP_CC_MDSS_DPTX3_AUX_CLK,
        Limits::NONE,
        gate(
            0x80b8,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX3_AUX_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX3_AUX_CLK_SRC,
        VDD_3,
        root(17, 0x835c, 0, false, false, MUX_3, Mode::Table, RATES_1)
    ),
    clock!(
        DISP_CC_MDSS_DPTX3_CRYPTO_CLK,
        Limits::NONE,
        gate(
            0x80bc,
            Halt::Voted,
            false,
            Some(DISP_CC_MDSS_DPTX3_LINK_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX3_LINK_CLK,
        Limits::NONE,
        gate(
            0x80b0,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX3_LINK_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX3_LINK_CLK_SRC,
        VDD_8,
        root(18, 0x8340, 0, false, false, MUX_6, Mode::Byte, &[])
    ),
    clock!(
        DISP_CC_MDSS_DPTX3_LINK_DIV_CLK_SRC,
        Limits::NONE,
        divider(0x8358, DISP_CC_MDSS_DPTX3_LINK_CLK_SRC, true)
    ),
    clock!(
        DISP_CC_MDSS_DPTX3_LINK_INTF_CLK,
        Limits::NONE,
        gate(
            0x80b4,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX3_LINK_DIV_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX3_PIXEL0_CLK,
        Limits::NONE,
        gate(
            0x80ac,
            Halt::Poll,
            false,
            Some(DISP_CC_MDSS_DPTX3_PIXEL0_CLK_SRC)
        )
    ),
    clock!(
        DISP_CC_MDSS_DPTX3_PIXEL0_CLK_SRC,
        VDD_7,
        root(19, 0x8328, 16, false, false, MUX_7, Mode::Dp, &[])
    ),
    clock!(
        DISP_CC_MDSS_ESC0_CLK,
        Limits::NONE,
        gate(0x8054, Halt::Poll, false, Some(DISP_CC_MDSS_ESC0_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_ESC0_CLK_SRC,
        VDD_9,
        root(20, 0x81cc, 0, false, false, MUX_8, Mode::Table, RATES_1)
    ),
    clock!(
        DISP_CC_MDSS_ESC1_CLK,
        Limits::NONE,
        gate(0x8058, Halt::Poll, false, Some(DISP_CC_MDSS_ESC1_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_ESC1_CLK_SRC,
        VDD_9,
        root(21, 0x81e4, 0, false, false, MUX_8, Mode::Table, RATES_1)
    ),
    clock!(
        DISP_CC_MDSS_MDP1_CLK,
        Limits::NONE,
        gate(0xa004, Halt::Poll, false, Some(DISP_CC_MDSS_MDP_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_MDP_CLK,
        Limits::NONE,
        gate(0x8010, Halt::Voted, false, Some(DISP_CC_MDSS_MDP_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_MDP_CLK_SRC,
        VDD_10,
        root(22, 0x8164, 0, true, false, MUX_9, Mode::Table, RATES_2)
    ),
    clock!(
        DISP_CC_MDSS_MDP_LUT1_CLK,
        Limits::NONE,
        gate(0xa014, Halt::Voted, false, Some(DISP_CC_MDSS_MDP_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_MDP_LUT_CLK,
        Limits::NONE,
        gate(0x8020, Halt::Voted, false, Some(DISP_CC_MDSS_MDP_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_MDP_SS_IP_CLK,
        Limits::NONE,
        gate(0x8030, Halt::Voted, false, Some(DISP_CC_MDSS_MDP_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_NON_GDSC_AHB_CLK,
        Limits::NONE,
        gate(0xc004, Halt::Voted, false, Some(DISP_CC_MDSS_AHB_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_PCLK0_CLK,
        Limits::NONE,
        gate(0x8004, Halt::Poll, false, Some(DISP_CC_MDSS_PCLK0_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_PCLK0_CLK_SRC,
        VDD_11,
        root(23, 0x811c, 8, false, false, MUX_2, Mode::Pixel, &[])
    ),
    clock!(
        DISP_CC_MDSS_PCLK1_CLK,
        Limits::NONE,
        gate(0x8008, Halt::Poll, false, Some(DISP_CC_MDSS_PCLK1_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_PCLK1_CLK_SRC,
        VDD_11,
        root(24, 0x8134, 8, false, false, MUX_2, Mode::Pixel, &[])
    ),
    clock!(
        DISP_CC_MDSS_PCLK2_CLK,
        Limits::NONE,
        gate(0x800c, Halt::Poll, false, Some(DISP_CC_MDSS_PCLK2_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_PCLK2_CLK_SRC,
        VDD_12,
        root(25, 0x814c, 8, false, false, MUX_2, Mode::Pixel, &[])
    ),
    clock!(DISP_CC_MDSS_RSCC_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(DISP_CC_MDSS_RSCC_VSYNC_CLK, Limits::NONE, Kind::Unused),
    clock!(
        DISP_CC_MDSS_VSYNC1_CLK,
        Limits::NONE,
        gate(0xa024, Halt::Poll, false, Some(DISP_CC_MDSS_VSYNC_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_VSYNC_CLK,
        Limits::NONE,
        gate(0x8040, Halt::Poll, false, Some(DISP_CC_MDSS_VSYNC_CLK_SRC))
    ),
    clock!(
        DISP_CC_MDSS_VSYNC_CLK_SRC,
        VDD_3,
        root(26, 0x817c, 0, false, false, MUX_3, Mode::Table, RATES_1)
    ),
    hole(84),
    hole(85),
    clock!(
        DISP_CC_PLL0,
        VDD_13,
        pll(0x0, None, Layout::Taycan(Some(&TRIM_0)), false, 257_143_000)
    ),
    clock!(
        DISP_CC_PLL1,
        VDD_13,
        pll(
            0x1000,
            None,
            Layout::Taycan(Some(&TRIM_1)),
            true,
            300_000_000
        )
    ),
    hole(88),
    clock!(DISP_CC_SLEEP_CLK, Limits::NONE, Kind::Unused),
    clock!(DISP_CC_XO_CLK, Limits::NONE, Kind::Unused),
];
/// Block resets.
pub mod reset {
    /// mdss core bcr.
    pub const DISP_CC_MDSS_CORE_BCR: u16 = 0;
    /// mdss core int2 bcr.
    pub const DISP_CC_MDSS_CORE_INT2_BCR: u16 = 1;
    /// mdss rscc bcr.
    pub const DISP_CC_MDSS_RSCC_BCR: u16 = 2;
}
/// Reset registers in binding order.
pub const RESETS: [usize; 3] = [0x8000, 0xa000, 0xc000];
/// Controller facts outside the descriptors.
pub(crate) const PROFILE: Profile = Profile {
    clocks: &CLOCKS,
    resets: &RESETS,
    ares: &[],
    votes: 0,
    probe: &[
        Poke {
            offset: 0xf000,
            mask: 0x10,
            value: 0x10,
        },
        Poke {
            offset: 0xe064,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0xe05c,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0xc00c,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0xc008,
            mask: 0x1,
            value: 0x1,
        },
    ],
    mem: &[],
    kept: &[DISP_CC_MDSS_MDP_CLK],
    crm: &[DISP_CC_MDSS_MDP_CLK_SRC, DISP_CC_PLL0],
    window: 0x2_0000,
    canoe: true,
};
