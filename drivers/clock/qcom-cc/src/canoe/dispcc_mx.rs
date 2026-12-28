// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/dispcc-canoe.c, vdd-level.h and
// include/dt-bindings/clock/qcom,dispcc-canoe.h.
// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
//! Canoe display oscillator, on the memory rail inside the display controller's window.
use super::{Profile, clock, gate, pll, root};
use crate::tree::{
    Descriptor, Frequency, Halt, Input, Layout, Limits, Mode, Mux, Rail, Source, Trim,
};
/// osc clk.
pub const DISP_CC_OSC_CLK: u16 = 0;
/// osc clk src.
pub const DISP_CC_OSC_CLK_SRC: u16 = 1;
/// pll2.
pub const DISP_CC_PLL2: u16 = 2;
const VDD_0: Limits = Limits::new(Rail::Mx, &[(38_400_000, 16)]);
const VDD_1: Limits = Limits::new(Rail::Mx, &[(153_600_000, 16)]);
const TRIM_0: Trim = Trim {
    l: 0x493,
    cal: 0x493,
    alpha: 0x0,
    config: [0x6000_0f68, 0x1_c808, 0x0, 0x400_82f4],
    user: [0x400, 0xe5_0302],
    test: [0x0, 0x80_c496, 0x4010_0080, 0x10_01bc, 0x20_03d8],
    off: false,
    boost: false,
};
const MUX_0: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(2, Source::Local(DISP_CC_PLL2)),
];
const RATES_0: &[Frequency] = &[Frequency::new(38_400_000, 2, 1, 0, 0)];
/// Descriptors indexed by hardware binding.
pub static CLOCKS: [Descriptor; 3] = [
    clock!(
        DISP_CC_OSC_CLK,
        Limits::NONE,
        gate(0x80c8, Halt::Poll, false, Some(DISP_CC_OSC_CLK_SRC))
    ),
    clock!(
        DISP_CC_OSC_CLK_SRC,
        VDD_0,
        root(0, 0x8104, 0, false, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        DISP_CC_PLL2,
        VDD_1,
        pll(0x2000, None, Layout::Pongo(&TRIM_0), false, 38_400_000)
    ),
];
/// Controller facts outside the descriptors.
pub(crate) const PROFILE: Profile = Profile {
    clocks: &CLOCKS,
    resets: &[],
    ares: &[],
    votes: 0,
    probe: &[],
    mem: &[],
    kept: &[],
    crm: &[],
    window: 0x2_0000,
    canoe: true,
};
