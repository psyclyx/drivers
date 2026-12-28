// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/gpucc-canoe.c, vdd-level.h and
// include/dt-bindings/clock/qcom,gpucc-canoe.h.
// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
//! Canoe graphics management clock controller.
use super::{Poke, Profile, clock, divider, gate, pll, post, root};
use crate::tree::{
    Descriptor, Frequency, Halt, Input, Kind, Layout, Limits, Mode, Mux, Rail, Source, Trim,
};
/// ahb clk.
pub const GPU_CC_AHB_CLK: u16 = 0;
/// cb clk (always on or unassigned).
pub const GPU_CC_CB_CLK: u16 = 1;
/// cx accu shift clk.
pub const GPU_CC_CX_ACCU_SHIFT_CLK: u16 = 2;
/// cx gmu clk.
pub const GPU_CC_CX_GMU_CLK: u16 = 3;
/// cxo aon clk (always on or unassigned).
pub const GPU_CC_CXO_AON_CLK: u16 = 4;
/// cxo clk.
pub const GPU_CC_CXO_CLK: u16 = 5;
/// demet clk.
pub const GPU_CC_DEMET_CLK: u16 = 6;
/// dpm clk.
pub const GPU_CC_DPM_CLK: u16 = 7;
/// ff clk src (always on or unassigned).
pub const GPU_CC_FF_CLK_SRC: u16 = 8;
/// freq measure clk.
pub const GPU_CC_FREQ_MEASURE_CLK: u16 = 9;
/// gmu clk src.
pub const GPU_CC_GMU_CLK_SRC: u16 = 10;
/// gpu smmu vote clk.
pub const GPU_CC_GPU_SMMU_VOTE_CLK: u16 = 11;
/// gx accu shift clk.
pub const GPU_CC_GX_ACCU_SHIFT_CLK: u16 = 12;
/// gx gmu clk.
pub const GPU_CC_GX_GMU_CLK: u16 = 13;
/// hub aon clk.
pub const GPU_CC_HUB_AON_CLK: u16 = 14;
/// hub clk src.
pub const GPU_CC_HUB_CLK_SRC: u16 = 15;
/// hub cx int clk.
pub const GPU_CC_HUB_CX_INT_CLK: u16 = 16;
/// hub div clk src.
pub const GPU_CC_HUB_DIV_CLK_SRC: u16 = 17;
/// memnoc gfx clk.
pub const GPU_CC_MEMNOC_GFX_CLK: u16 = 18;
/// pll0.
pub const GPU_CC_PLL0: u16 = 19;
/// pll0 out even.
pub const GPU_CC_PLL0_OUT_EVEN: u16 = 20;
/// rscc hub aon clk (always on or unassigned).
pub const GPU_CC_RSCC_HUB_AON_CLK: u16 = 21;
/// rscc xo aon clk (always on or unassigned).
pub const GPU_CC_RSCC_XO_AON_CLK: u16 = 22;
/// sleep clk (always on or unassigned).
pub const GPU_CC_SLEEP_CLK: u16 = 23;
const VDD_0: Limits = Limits::new(
    Rail::Cx,
    &[
        (475_000_000, 56),
        (575_000_000, 64),
        (700_000_000, 128),
        (725_000_000, 192),
        (750_000_000, 256),
    ],
)
.with(&[Rail::Mx]);
const VDD_1: Limits = Limits::new(
    Rail::Cx,
    &[
        (150_000_000, 56),
        (200_000_000, 64),
        (300_000_000, 128),
        (400_000_000, 192),
    ],
);
const VDD_2: Limits = Limits::new(
    Rail::Mx,
    &[
        (621_000_000, 52),
        (1_600_000_000, 56),
        (2_000_000_000, 256),
        (2_500_000_000, 384),
    ],
);
const TRIM_0: Trim = Trim {
    l: 0x31,
    cal: 0x44,
    alpha: 0x7aaa,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x408, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: true,
    boost: false,
};
const MUX_0: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPU_CC_PLL0)),
    Mux(2, Source::Local(GPU_CC_PLL0_OUT_EVEN)),
    Mux(3, Source::Local(GPU_CC_PLL0)),
    Mux(5, Source::Input(Input::GpuGpll0)),
    Mux(6, Source::Input(Input::GpuGpll0Div)),
];
const RATES_0: &[Frequency] = &[
    Frequency::new(19_200_000, 0, 1, 0, 0),
    Frequency::new(200_000_000, 2, 1, 0, 0),
    Frequency::new(300_000_000, 2, 1, 0, 0),
    Frequency::new(475_000_000, 2, 1, 0, 0),
    Frequency::new(575_000_000, 2, 1, 0, 0),
    Frequency::new(700_000_000, 2, 1, 0, 0),
    Frequency::new(725_000_000, 2, 1, 0, 0),
    Frequency::new(750_000_000, 2, 1, 0, 0),
];
const RATES_1: &[Frequency] = &[
    Frequency::new(100_000_000, 6, 5, 0, 0),
    Frequency::new(120_000_000, 6, 4, 0, 0),
    Frequency::new(150_000_000, 6, 3, 0, 0),
    Frequency::new(200_000_000, 5, 5, 0, 0),
    Frequency::new(300_000_000, 5, 3, 0, 0),
    Frequency::new(400_000_000, 5, 2, 0, 0),
];
/// Descriptors indexed by hardware binding.
pub static CLOCKS: [Descriptor; 24] = [
    clock!(
        GPU_CC_AHB_CLK,
        Limits::NONE,
        gate(0x90bc, Halt::Delay, false, Some(GPU_CC_HUB_DIV_CLK_SRC))
    ),
    clock!(GPU_CC_CB_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GPU_CC_CX_ACCU_SHIFT_CLK,
        Limits::NONE,
        gate(0x9104, Halt::Voted, false, None)
    ),
    clock!(
        GPU_CC_CX_GMU_CLK,
        Limits::NONE,
        gate(0x90d4, Halt::Voted, false, Some(GPU_CC_GMU_CLK_SRC))
    ),
    clock!(GPU_CC_CXO_AON_CLK, Limits::NONE, Kind::Unused),
    clock!(
        GPU_CC_CXO_CLK,
        Limits::NONE,
        gate(0x90e4, Halt::Poll, false, None)
    ),
    clock!(
        GPU_CC_DEMET_CLK,
        Limits::NONE,
        gate(0x9010, Halt::Voted, false, None)
    ),
    clock!(
        GPU_CC_DPM_CLK,
        Limits::NONE,
        gate(0x9108, Halt::Poll, false, None)
    ),
    clock!(GPU_CC_FF_CLK_SRC, Limits::NONE, Kind::Unused),
    clock!(
        GPU_CC_FREQ_MEASURE_CLK,
        Limits::NONE,
        gate(0x900c, Halt::Poll, false, None)
    ),
    clock!(
        GPU_CC_GMU_CLK_SRC,
        VDD_0,
        root(0, 0x9318, 0, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        GPU_CC_GPU_SMMU_VOTE_CLK,
        Limits::NONE,
        gate(0x7000, Halt::Voted, false, None)
    ),
    clock!(
        GPU_CC_GX_ACCU_SHIFT_CLK,
        Limits::NONE,
        gate(0x9070, Halt::Voted, false, None)
    ),
    clock!(
        GPU_CC_GX_GMU_CLK,
        Limits::NONE,
        gate(0x9060, Halt::Poll, false, Some(GPU_CC_GMU_CLK_SRC))
    ),
    clock!(
        GPU_CC_HUB_AON_CLK,
        Limits::NONE,
        gate(0x93ec, Halt::Voted, false, Some(GPU_CC_HUB_CLK_SRC))
    ),
    clock!(
        GPU_CC_HUB_CLK_SRC,
        VDD_1,
        root(1, 0x93f0, 0, true, false, MUX_0, Mode::Table, RATES_1)
    ),
    clock!(
        GPU_CC_HUB_CX_INT_CLK,
        Limits::NONE,
        gate(0x90e8, Halt::Voted, false, Some(GPU_CC_HUB_CLK_SRC))
    ),
    clock!(
        GPU_CC_HUB_DIV_CLK_SRC,
        Limits::NONE,
        divider(0x9430, GPU_CC_HUB_CLK_SRC, true)
    ),
    clock!(
        GPU_CC_MEMNOC_GFX_CLK,
        Limits::NONE,
        gate(0x90ec, Halt::Voted, false, None)
    ),
    clock!(
        GPU_CC_PLL0,
        VDD_2,
        pll(0x0, None, Layout::Taycan(Some(&TRIM_0)), true, 950_000_000)
    ),
    clock!(GPU_CC_PLL0_OUT_EVEN, Limits::NONE, post(GPU_CC_PLL0, 2)),
    clock!(GPU_CC_RSCC_HUB_AON_CLK, Limits::NONE, Kind::Unused),
    clock!(GPU_CC_RSCC_XO_AON_CLK, Limits::NONE, Kind::Unused),
    clock!(GPU_CC_SLEEP_CLK, Limits::NONE, Kind::Unused),
];
/// Block resets.
pub mod reset {
    /// cb bcr.
    pub const GPU_CC_CB_BCR: u16 = 0;
    /// cx bcr.
    pub const GPU_CC_CX_BCR: u16 = 1;
    /// fast hub bcr.
    pub const GPU_CC_FAST_HUB_BCR: u16 = 2;
    /// ff bcr.
    pub const GPU_CC_FF_BCR: u16 = 3;
    /// gmu bcr.
    pub const GPU_CC_GMU_BCR: u16 = 4;
    /// gx bcr.
    pub const GPU_CC_GX_BCR: u16 = 5;
    /// xo bcr.
    pub const GPU_CC_XO_BCR: u16 = 6;
}
/// Reset registers in binding order.
pub const RESETS: [usize; 7] = [0x93a0, 0x907c, 0x93e4, 0x9470, 0x9314, 0x905c, 0x9000];
/// Controller facts outside the descriptors.
pub(crate) const PROFILE: Profile = Profile {
    clocks: &CLOCKS,
    resets: &RESETS,
    ares: &[],
    votes: 0,
    probe: &[
        Poke {
            offset: 0x93a4,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x9008,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x93e8,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x9004,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x90cc,
            mask: 0x1,
            value: 0x1,
        },
    ],
    mem: &[],
    kept: &[GPU_CC_CX_GMU_CLK, GPU_CC_HUB_AON_CLK, GPU_CC_HUB_CX_INT_CLK],
    crm: &[],
    window: 0x9800,
    canoe: true,
};
