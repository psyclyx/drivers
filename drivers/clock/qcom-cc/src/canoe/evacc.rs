// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/evacc-canoe.c, vdd-level.h and
// include/dt-bindings/clock/qcom,evacc-canoe.h.
// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
//! Canoe computer vision clock controller.
use super::{Memory, Poke, Profile, clock, divider, gate, pll, root};
use crate::tree::{
    Descriptor, Frequency, Halt, Input, Kind, Layout, Limits, Mode, Mux, Rail, Source, Trim,
};
/// ahb clk (always on or unassigned).
pub const EVA_CC_AHB_CLK: u16 = 0;
/// ahb clk src.
pub const EVA_CC_AHB_CLK_SRC: u16 = 1;
/// mvs0 clk.
pub const EVA_CC_MVS0_CLK: u16 = 2;
/// mvs0 clk src.
pub const EVA_CC_MVS0_CLK_SRC: u16 = 3;
/// mvs0 div clk src.
pub const EVA_CC_MVS0_DIV_CLK_SRC: u16 = 4;
/// mvs0 freerun clk.
pub const EVA_CC_MVS0_FREERUN_CLK: u16 = 5;
/// mvs0 shift clk.
pub const EVA_CC_MVS0_SHIFT_CLK: u16 = 6;
/// mvs0c clk.
pub const EVA_CC_MVS0C_CLK: u16 = 7;
/// mvs0c div2 div clk src.
pub const EVA_CC_MVS0C_DIV2_DIV_CLK_SRC: u16 = 8;
/// mvs0c freerun clk.
pub const EVA_CC_MVS0C_FREERUN_CLK: u16 = 9;
/// mvs0c shift clk.
pub const EVA_CC_MVS0C_SHIFT_CLK: u16 = 10;
/// pll0.
pub const EVA_CC_PLL0: u16 = 11;
/// sleep clk (always on or unassigned).
pub const EVA_CC_SLEEP_CLK: u16 = 12;
/// ts xo clk (always on or unassigned).
pub const EVA_CC_TS_XO_CLK: u16 = 13;
/// xo clk (always on or unassigned).
pub const EVA_CC_XO_CLK: u16 = 14;
/// xo clk src.
pub const EVA_CC_XO_CLK_SRC: u16 = 15;
const VDD_0: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (1_050_000_000, 56),
        (1_200_000_000, 64),
        (1_350_000_000, 128),
        (1_500_000_000, 192),
        (1_650_000_000, 256),
    ],
)
.with(&[Rail::Mxc]);
const VDD_1: Limits = Limits::new(
    Rail::Mxc,
    &[
        (621_000_000, 52),
        (1_600_000_000, 56),
        (2_000_000_000, 256),
        (2_500_000_000, 384),
    ],
);
const TRIM_0: Trim = Trim {
    l: 0x36,
    cal: 0x44,
    alpha: 0xb000,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x8, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: true,
    boost: false,
};
const MUX_0: &[Mux] = &[Mux(0, Source::Input(Input::XoAlways))];
const MUX_1: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(EVA_CC_PLL0)),
];
const RATES_0: &[Frequency] = &[Frequency::new(19_200_000, 0, 1, 0, 0)];
const RATES_1: &[Frequency] = &[
    Frequency::new(1_050_000_000, 1, 1, 0, 0),
    Frequency::new(1_200_000_000, 1, 1, 0, 0),
    Frequency::new(1_350_000_000, 1, 1, 0, 0),
    Frequency::new(1_500_000_000, 1, 1, 0, 0),
    Frequency::new(1_650_000_000, 1, 1, 0, 0),
];
/// Descriptors indexed by hardware binding.
pub static CLOCKS: [Descriptor; 16] = [
    clock!(EVA_CC_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(
        EVA_CC_AHB_CLK_SRC,
        Limits::NONE,
        root(0, 0x8018, 0, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        EVA_CC_MVS0_CLK,
        Limits::NONE,
        gate(0x807c, Halt::Voted, true, Some(EVA_CC_MVS0_DIV_CLK_SRC))
    ),
    clock!(
        EVA_CC_MVS0_CLK_SRC,
        VDD_0,
        root(1, 0x8000, 0, true, false, MUX_1, Mode::Table, RATES_1)
    ),
    clock!(
        EVA_CC_MVS0_DIV_CLK_SRC,
        Limits::NONE,
        divider(0x809c, EVA_CC_MVS0_CLK_SRC, true)
    ),
    clock!(
        EVA_CC_MVS0_FREERUN_CLK,
        Limits::NONE,
        gate(0x808c, Halt::Poll, false, Some(EVA_CC_MVS0_DIV_CLK_SRC))
    ),
    clock!(
        EVA_CC_MVS0_SHIFT_CLK,
        Limits::NONE,
        gate(0x80dc, Halt::Voted, true, Some(EVA_CC_XO_CLK_SRC))
    ),
    clock!(
        EVA_CC_MVS0C_CLK,
        Limits::NONE,
        gate(
            0x804c,
            Halt::Poll,
            false,
            Some(EVA_CC_MVS0C_DIV2_DIV_CLK_SRC)
        )
    ),
    clock!(
        EVA_CC_MVS0C_DIV2_DIV_CLK_SRC,
        Limits::NONE,
        divider(0x8060, EVA_CC_MVS0_CLK_SRC, true)
    ),
    clock!(
        EVA_CC_MVS0C_FREERUN_CLK,
        Limits::NONE,
        gate(
            0x805c,
            Halt::Poll,
            false,
            Some(EVA_CC_MVS0C_DIV2_DIV_CLK_SRC)
        )
    ),
    clock!(
        EVA_CC_MVS0C_SHIFT_CLK,
        Limits::NONE,
        gate(0x80e0, Halt::Voted, true, Some(EVA_CC_XO_CLK_SRC))
    ),
    clock!(
        EVA_CC_PLL0,
        VDD_1,
        pll(
            0x0,
            None,
            Layout::Taycan(Some(&TRIM_0)),
            true,
            1_050_000_000
        )
    ),
    clock!(EVA_CC_SLEEP_CLK, Limits::NONE, Kind::Unused),
    clock!(EVA_CC_TS_XO_CLK, Limits::NONE, Kind::Unused),
    clock!(EVA_CC_XO_CLK, Limits::NONE, Kind::Unused),
    clock!(
        EVA_CC_XO_CLK_SRC,
        Limits::NONE,
        root(2, 0x80bc, 0, true, false, MUX_0, Mode::Table, RATES_0)
    ),
];
/// Block resets.
pub mod reset {
    /// interface bcr.
    pub const EVA_CC_INTERFACE_BCR: u16 = 0;
    /// mvs0 bcr.
    pub const EVA_CC_MVS0_BCR: u16 = 1;
    /// mvs0c clk ares.
    pub const EVA_CC_MVS0C_CLK_ARES: u16 = 2;
    /// mvs0c bcr.
    pub const EVA_CC_MVS0C_BCR: u16 = 3;
}
/// Reset registers in binding order.
pub const RESETS: [usize; 4] = [0x80a0, 0x8064, 0x804c, 0x8030];
/// Controller facts outside the descriptors.
pub(crate) const PROFILE: Profile = Profile {
    clocks: &CLOCKS,
    resets: &RESETS,
    ares: &[reset::EVA_CC_MVS0C_CLK_ARES],
    votes: 0,
    probe: &[
        Poke {
            offset: 0x8040,
            mask: 0x3e0_0000,
            value: 0x3e0_0000,
        },
        Poke {
            offset: 0x8074,
            mask: 0x3e0_0000,
            value: 0x3e0_0000,
        },
        Poke {
            offset: 0x80a4,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x80e4,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x80d8,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x80d4,
            mask: 0x1,
            value: 0x1,
        },
    ],
    mem: &[(
        EVA_CC_MVS0_FREERUN_CLK,
        Memory {
            offset: 0x8090,
            mask: 0x8,
            ack: 0x8090,
            ack_mask: 0xc00,
        },
    )],
    kept: &[],
    crm: &[],
    window: 0x1_0000,
    canoe: true,
};
