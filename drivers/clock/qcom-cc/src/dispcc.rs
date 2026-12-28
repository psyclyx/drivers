// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/dispcc-holi.c, vdd-level-holi.h and
// include/dt-bindings/clock/qcom,dispcc-holi.h.
// Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
//! Holi DISPCC bindings, rate tables, voltage levels and register offsets.
use crate::tree::{
    Branch, Descriptor, Divider, Frequency, Halt, Init, Input, Kind, Layout, Limits, Mode, Mux,
    Pll, Rail, Root, Source,
};
/// pll0.
pub const DISP_CC_PLL0: u16 = 0;
/// mdss ahb clk.
pub const DISP_CC_MDSS_AHB_CLK: u16 = 1;
/// mdss ahb clk src.
pub const DISP_CC_MDSS_AHB_CLK_SRC: u16 = 2;
/// mdss byte0 clk.
pub const DISP_CC_MDSS_BYTE0_CLK: u16 = 3;
/// mdss byte0 clk src.
pub const DISP_CC_MDSS_BYTE0_CLK_SRC: u16 = 4;
/// mdss byte0 div clk src.
pub const DISP_CC_MDSS_BYTE0_DIV_CLK_SRC: u16 = 5;
/// mdss byte0 intf clk.
pub const DISP_CC_MDSS_BYTE0_INTF_CLK: u16 = 6;
/// mdss esc0 clk.
pub const DISP_CC_MDSS_ESC0_CLK: u16 = 7;
/// mdss esc0 clk src.
pub const DISP_CC_MDSS_ESC0_CLK_SRC: u16 = 8;
/// mdss mdp clk.
pub const DISP_CC_MDSS_MDP_CLK: u16 = 9;
/// mdss mdp clk src.
pub const DISP_CC_MDSS_MDP_CLK_SRC: u16 = 10;
/// mdss mdp lut clk.
pub const DISP_CC_MDSS_MDP_LUT_CLK: u16 = 11;
/// mdss non gdsc ahb clk.
pub const DISP_CC_MDSS_NON_GDSC_AHB_CLK: u16 = 12;
/// mdss pclk0 clk.
pub const DISP_CC_MDSS_PCLK0_CLK: u16 = 13;
/// mdss pclk0 clk src.
pub const DISP_CC_MDSS_PCLK0_CLK_SRC: u16 = 14;
/// mdss rot clk.
pub const DISP_CC_MDSS_ROT_CLK: u16 = 15;
/// mdss rot clk src.
pub const DISP_CC_MDSS_ROT_CLK_SRC: u16 = 16;
/// mdss rscc ahb clk.
pub const DISP_CC_MDSS_RSCC_AHB_CLK: u16 = 17;
/// mdss rscc vsync clk.
pub const DISP_CC_MDSS_RSCC_VSYNC_CLK: u16 = 18;
/// mdss vsync clk.
pub const DISP_CC_MDSS_VSYNC_CLK: u16 = 19;
/// mdss vsync clk src.
pub const DISP_CC_MDSS_VSYNC_CLK_SRC: u16 = 20;
/// sleep clk.
pub const DISP_CC_SLEEP_CLK: u16 = 21;
/// xo clk.
pub const DISP_CC_XO_CLK: u16 = 22;
/// Reset binding numbers.
pub mod reset {
    /// mdss core bcr.
    pub const DISP_CC_MDSS_CORE_BCR: u16 = 0;
    /// mdss rscc bcr.
    pub const DISP_CC_MDSS_RSCC_BCR: u16 = 1;
}
/// Block reset register offsets, ordered by reset binding.
pub const RESETS: [usize; 2] = [0x1000, 0x2000];
const VDD_0: Limits = Limits::new(
    Rail::Cx,
    &[
        (615_000_000, 48),
        (1_066_000_000, 128),
        (1_600_000_000, 192),
        (2_000_000_000, 256),
    ],
);
const DISP_CC_PLL0_INIT: Init = Init {
    l: 0x3a,
    alpha: 0x5555,
    cal: 0x32,
    config: 0x2048_5699,
    config_hi: 0x2067,
    test: 0x4000_0000,
    test_hi: 0x2,
    user: 0x0,
    user_hi: 0x4805,
};
const VDD_1: Limits = Limits::new(
    Rail::Cx,
    &[(19_200_000, 64), (37_500_000, 128), (75_000_000, 256)],
);
const VDD_2: Limits = Limits::new(
    Rail::Cx,
    &[(187_500_000, 64), (300_000_000, 128), (358_000_000, 192)],
);
const VDD_3: Limits = Limits::new(Rail::Cx, &[(19_200_000, 64)]);
const VDD_4: Limits = Limits::new(
    Rail::Cx,
    &[
        (200_000_000, 64),
        (300_000_000, 128),
        (373_333_333, 192),
        (448_000_000, 256),
        (560_000_000, 384),
    ],
);
const VDD_5: Limits = Limits::new(
    Rail::Cx,
    &[(300_000_000, 64), (525_000_000, 128), (625_000_000, 192)],
);
const MUX_2: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(4, Source::Input(Input::GccDisp)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_0: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Input(Input::Byte)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_1: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(DISP_CC_PLL0)),
    Mux(4, Source::Input(Input::GccDisp)),
    Mux(5, Source::Local(DISP_CC_PLL0)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_3: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Input(Input::Dsi)),
    Mux(7, Source::Input(Input::Test)),
];
const MUX_4: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(7, Source::Input(Input::Test)),
];
const FTBL_DISP_CC_MDSS_AHB_CLK_SRC: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(37_500_000, 4, 15, 0, 0),
    Frequency::new(75_000_000, 4, 7, 0, 0),
];
const FTBL_DISP_CC_MDSS_ESC0_CLK_SRC: &[Frequency] = &[Frequency::new(19_200_000, 0, 1, 0, 0)];
const FTBL_DISP_CC_MDSS_MDP_CLK_SRC: &[Frequency] = &[
    Frequency::new(200_000_000, 4, 2, 0, 0),
    Frequency::new(300_000_000, 4, 1, 0, 0),
    Frequency::new(373_333_333, 1, 5, 0, 0),
    Frequency::new(448_000_000, 1, 4, 0, 0),
    Frequency::new(560_000_000, 1, 3, 0, 0),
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
pub static CLOCKS: [Descriptor; 23] = [
    clock!(
        DISP_CC_PLL0,
        VDD_0,
        Kind::Pll(Pll {
            base: 0x0,
            vote: None,
            layout: Layout::Fabia,
            variable: true,
            nominal: 1_120_000_000,
            init: Some(&DISP_CC_PLL0_INIT)
        })
    ),
    clock!(
        DISP_CC_MDSS_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x104c,
            bit: 0,
            halt: 0x104c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_AHB_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_AHB_CLK_SRC,
        VDD_1,
        Kind::Root(Root {
            slot: 0,
            cmd: 0x115c,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_2,
            mode: Mode::Table,
            rates: FTBL_DISP_CC_MDSS_AHB_CLK_SRC
        })
    ),
    clock!(
        DISP_CC_MDSS_BYTE0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x102c,
            bit: 0,
            halt: 0x102c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_BYTE0_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_BYTE0_CLK_SRC,
        VDD_2,
        Kind::Root(Root {
            slot: 1,
            cmd: 0x10c4,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: true,
            mux: MUX_0,
            mode: Mode::Byte,
            rates: &[]
        })
    ),
    clock!(
        DISP_CC_MDSS_BYTE0_DIV_CLK_SRC,
        Limits::NONE,
        Kind::Divider(Divider {
            offset: 0x10dc,
            parent: DISP_CC_MDSS_BYTE0_CLK_SRC,
            width: 2,
            read_only: true
        })
    ),
    clock!(
        DISP_CC_MDSS_BYTE0_INTF_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1030,
            bit: 0,
            halt: 0x1030,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_BYTE0_DIV_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_ESC0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1034,
            bit: 0,
            halt: 0x1034,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_ESC0_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_ESC0_CLK_SRC,
        VDD_3,
        Kind::Root(Root {
            slot: 2,
            cmd: 0x10e0,
            mnd: 0,
            safe: false,
            dfs: false,
            propagate: true,
            mux: MUX_0,
            mode: Mode::Table,
            rates: FTBL_DISP_CC_MDSS_ESC0_CLK_SRC
        })
    ),
    clock!(
        DISP_CC_MDSS_MDP_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1010,
            bit: 0,
            halt: 0x1010,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_MDP_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_MDP_CLK_SRC,
        VDD_4,
        Kind::Root(Root {
            slot: 3,
            cmd: 0x107c,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_DISP_CC_MDSS_MDP_CLK_SRC
        })
    ),
    clock!(
        DISP_CC_MDSS_MDP_LUT_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1020,
            bit: 0,
            halt: 0x1020,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_MDP_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_NON_GDSC_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x2004,
            bit: 0,
            halt: 0x2004,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_AHB_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_PCLK0_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x100c,
            bit: 0,
            halt: 0x100c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_PCLK0_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_PCLK0_CLK_SRC,
        VDD_5,
        Kind::Root(Root {
            slot: 4,
            cmd: 0x1064,
            mnd: 8,
            safe: true,
            dfs: false,
            propagate: true,
            mux: MUX_3,
            mode: Mode::Pixel,
            rates: &[]
        })
    ),
    clock!(
        DISP_CC_MDSS_ROT_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1018,
            bit: 0,
            halt: 0x1018,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_ROT_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_ROT_CLK_SRC,
        VDD_4,
        Kind::Root(Root {
            slot: 5,
            cmd: 0x1094,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: false,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_DISP_CC_MDSS_MDP_CLK_SRC
        })
    ),
    clock!(
        DISP_CC_MDSS_RSCC_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x200c,
            bit: 0,
            halt: 0x200c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_AHB_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_RSCC_VSYNC_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x2008,
            bit: 0,
            halt: 0x2008,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_VSYNC_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_VSYNC_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1028,
            bit: 0,
            halt: 0x1028,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(DISP_CC_MDSS_VSYNC_CLK_SRC)
        })
    ),
    clock!(
        DISP_CC_MDSS_VSYNC_CLK_SRC,
        VDD_3,
        Kind::Root(Root {
            slot: 6,
            cmd: 0x10ac,
            mnd: 0,
            safe: false,
            dfs: false,
            propagate: false,
            mux: MUX_4,
            mode: Mode::Table,
            rates: FTBL_DISP_CC_MDSS_ESC0_CLK_SRC
        })
    ),
    clock!(
        DISP_CC_SLEEP_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5004,
            bit: 0,
            halt: 0x5004,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        DISP_CC_XO_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x5008,
            bit: 0,
            halt: 0x5008,
            check: Halt::Poll,
            hwcg: false,
            critical: true,
            parent: None
        })
    ),
];
