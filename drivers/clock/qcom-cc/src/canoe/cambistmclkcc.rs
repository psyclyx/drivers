// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/cambistmclkcc-canoe.c, vdd-level.h and
// include/dt-bindings/clock/qcom,cambistmclkcc-canoe.h.
// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
//! Canoe camera sensor master clock controller.
use super::{Poke, Profile, clock, gate, pll, root};
use crate::tree::{
    Descriptor, Frequency, Halt, Input, Kind, Layout, Limits, Mode, Mux, Rail, Source, Trim,
};
/// debug clk (always on or unassigned).
pub const CAM_BIST_MCLK_CC_DEBUG_CLK: u16 = 0;
/// debug div clk src (always on or unassigned).
pub const CAM_BIST_MCLK_CC_DEBUG_DIV_CLK_SRC: u16 = 1;
/// mclk0 clk.
pub const CAM_BIST_MCLK_CC_MCLK0_CLK: u16 = 2;
/// mclk0 clk src.
pub const CAM_BIST_MCLK_CC_MCLK0_CLK_SRC: u16 = 3;
/// mclk1 clk.
pub const CAM_BIST_MCLK_CC_MCLK1_CLK: u16 = 4;
/// mclk1 clk src.
pub const CAM_BIST_MCLK_CC_MCLK1_CLK_SRC: u16 = 5;
/// mclk2 clk.
pub const CAM_BIST_MCLK_CC_MCLK2_CLK: u16 = 6;
/// mclk2 clk src.
pub const CAM_BIST_MCLK_CC_MCLK2_CLK_SRC: u16 = 7;
/// mclk3 clk.
pub const CAM_BIST_MCLK_CC_MCLK3_CLK: u16 = 8;
/// mclk3 clk src.
pub const CAM_BIST_MCLK_CC_MCLK3_CLK_SRC: u16 = 9;
/// mclk4 clk.
pub const CAM_BIST_MCLK_CC_MCLK4_CLK: u16 = 10;
/// mclk4 clk src.
pub const CAM_BIST_MCLK_CC_MCLK4_CLK_SRC: u16 = 11;
/// mclk5 clk.
pub const CAM_BIST_MCLK_CC_MCLK5_CLK: u16 = 12;
/// mclk5 clk src.
pub const CAM_BIST_MCLK_CC_MCLK5_CLK_SRC: u16 = 13;
/// mclk6 clk.
pub const CAM_BIST_MCLK_CC_MCLK6_CLK: u16 = 14;
/// mclk6 clk src.
pub const CAM_BIST_MCLK_CC_MCLK6_CLK_SRC: u16 = 15;
/// mclk7 clk.
pub const CAM_BIST_MCLK_CC_MCLK7_CLK: u16 = 16;
/// mclk7 clk src.
pub const CAM_BIST_MCLK_CC_MCLK7_CLK_SRC: u16 = 17;
/// pll0.
pub const CAM_BIST_MCLK_CC_PLL0: u16 = 18;
/// pll test clk (always on or unassigned).
pub const CAM_BIST_MCLK_CC_PLL_TEST_CLK: u16 = 19;
/// pll test div clk src (always on or unassigned).
pub const CAM_BIST_MCLK_CC_PLL_TEST_DIV_CLK_SRC: u16 = 20;
/// sleep clk (always on or unassigned).
pub const CAM_BIST_MCLK_CC_SLEEP_CLK: u16 = 21;
const VDD_0: Limits = Limits::new(Rail::Mx, &[(68_571_429, 56)]);
const VDD_1: Limits = Limits::new(Rail::Mx, &[(1_171_200_000, 128)]);
const TRIM_0: Trim = Trim {
    l: 0x32,
    cal: 0x32,
    alpha: 0x0,
    config: [0x1200_0000, 0x89_0263, 0x1af0_4237, 0x0],
    user: [0x0, 0x0],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: false,
    boost: false,
};
const MUX_0: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(3, Source::Local(CAM_BIST_MCLK_CC_PLL0)),
    Mux(5, Source::Local(CAM_BIST_MCLK_CC_PLL0)),
];
const RATES_0: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(24_000_000, 3, 19, 1, 4),
    Frequency::new(68_571_429, 5, 27, 0, 0),
];
/// Descriptors indexed by hardware binding.
pub static CLOCKS: [Descriptor; 22] = [
    clock!(CAM_BIST_MCLK_CC_DEBUG_CLK, Limits::NONE, Kind::Unused),
    clock!(
        CAM_BIST_MCLK_CC_DEBUG_DIV_CLK_SRC,
        Limits::NONE,
        Kind::Unused
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK0_CLK,
        Limits::NONE,
        gate(
            0x4018,
            Halt::Poll,
            false,
            Some(CAM_BIST_MCLK_CC_MCLK0_CLK_SRC)
        )
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK0_CLK_SRC,
        VDD_0,
        root(0, 0x4000, 8, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK1_CLK,
        Limits::NONE,
        gate(
            0x4034,
            Halt::Poll,
            false,
            Some(CAM_BIST_MCLK_CC_MCLK1_CLK_SRC)
        )
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK1_CLK_SRC,
        VDD_0,
        root(1, 0x401c, 8, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK2_CLK,
        Limits::NONE,
        gate(
            0x4050,
            Halt::Poll,
            false,
            Some(CAM_BIST_MCLK_CC_MCLK2_CLK_SRC)
        )
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK2_CLK_SRC,
        VDD_0,
        root(2, 0x4038, 8, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK3_CLK,
        Limits::NONE,
        gate(
            0x406c,
            Halt::Poll,
            false,
            Some(CAM_BIST_MCLK_CC_MCLK3_CLK_SRC)
        )
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK3_CLK_SRC,
        VDD_0,
        root(3, 0x4054, 8, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK4_CLK,
        Limits::NONE,
        gate(
            0x4088,
            Halt::Poll,
            false,
            Some(CAM_BIST_MCLK_CC_MCLK4_CLK_SRC)
        )
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK4_CLK_SRC,
        VDD_0,
        root(4, 0x4070, 8, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK5_CLK,
        Limits::NONE,
        gate(
            0x40a4,
            Halt::Poll,
            false,
            Some(CAM_BIST_MCLK_CC_MCLK5_CLK_SRC)
        )
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK5_CLK_SRC,
        VDD_0,
        root(5, 0x408c, 8, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK6_CLK,
        Limits::NONE,
        gate(
            0x40c0,
            Halt::Poll,
            false,
            Some(CAM_BIST_MCLK_CC_MCLK6_CLK_SRC)
        )
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK6_CLK_SRC,
        VDD_0,
        root(6, 0x40a8, 8, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK7_CLK,
        Limits::NONE,
        gate(
            0x40dc,
            Halt::Poll,
            false,
            Some(CAM_BIST_MCLK_CC_MCLK7_CLK_SRC)
        )
    ),
    clock!(
        CAM_BIST_MCLK_CC_MCLK7_CLK_SRC,
        VDD_0,
        root(7, 0x40c4, 8, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        CAM_BIST_MCLK_CC_PLL0,
        VDD_1,
        pll(0x0, None, Layout::Rivian(&TRIM_0), false, 960_000_000)
    ),
    clock!(CAM_BIST_MCLK_CC_PLL_TEST_CLK, Limits::NONE, Kind::Unused),
    clock!(
        CAM_BIST_MCLK_CC_PLL_TEST_DIV_CLK_SRC,
        Limits::NONE,
        Kind::Unused
    ),
    clock!(CAM_BIST_MCLK_CC_SLEEP_CLK, Limits::NONE, Kind::Unused),
];
/// Controller facts outside the descriptors.
pub(crate) const PROFILE: Profile = Profile {
    clocks: &CLOCKS,
    resets: &[],
    ares: &[],
    votes: 0,
    probe: &[Poke {
        offset: 0x40e0,
        mask: 0x1,
        value: 0x1,
    }],
    mem: &[],
    kept: &[],
    crm: &[],
    window: 0x6000,
    canoe: true,
};
