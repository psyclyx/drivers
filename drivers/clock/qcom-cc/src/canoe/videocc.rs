// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/videocc-canoe.c, vdd-level.h and
// include/dt-bindings/clock/qcom,videocc-canoe.h.
// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
//! Canoe video clock controller, second silicon revision.
use super::{Memory, Poke, Profile, clock, gate, pll, root};
use crate::tree::{
    Descriptor, Frequency, Halt, Input, Kind, Layout, Limits, Mode, Mux, Rail, Source, Trim,
};
/// ahb clk (always on or unassigned).
pub const VIDEO_CC_AHB_CLK: u16 = 0;
/// ahb clk src.
pub const VIDEO_CC_AHB_CLK_SRC: u16 = 1;
/// mvs0 clk.
pub const VIDEO_CC_MVS0_CLK: u16 = 2;
/// mvs0 clk src.
pub const VIDEO_CC_MVS0_CLK_SRC: u16 = 3;
/// mvs0 freerun clk.
pub const VIDEO_CC_MVS0_FREERUN_CLK: u16 = 4;
/// mvs0 shift clk.
pub const VIDEO_CC_MVS0_SHIFT_CLK: u16 = 5;
/// mvs0 vpp0 clk.
pub const VIDEO_CC_MVS0_VPP0_CLK: u16 = 6;
/// mvs0 vpp0 freerun clk.
pub const VIDEO_CC_MVS0_VPP0_FREERUN_CLK: u16 = 7;
/// mvs0 vpp1 clk.
pub const VIDEO_CC_MVS0_VPP1_CLK: u16 = 8;
/// mvs0 vpp1 freerun clk.
pub const VIDEO_CC_MVS0_VPP1_FREERUN_CLK: u16 = 9;
/// mvs0a clk.
pub const VIDEO_CC_MVS0A_CLK: u16 = 10;
/// mvs0a clk src.
pub const VIDEO_CC_MVS0A_CLK_SRC: u16 = 11;
/// mvs0a freerun clk.
pub const VIDEO_CC_MVS0A_FREERUN_CLK: u16 = 12;
/// mvs0b clk.
pub const VIDEO_CC_MVS0B_CLK: u16 = 13;
/// mvs0b clk src.
pub const VIDEO_CC_MVS0B_CLK_SRC: u16 = 14;
/// mvs0b freerun clk.
pub const VIDEO_CC_MVS0B_FREERUN_CLK: u16 = 15;
/// mvs0c clk.
pub const VIDEO_CC_MVS0C_CLK: u16 = 16;
/// mvs0c clk src.
pub const VIDEO_CC_MVS0C_CLK_SRC: u16 = 17;
/// mvs0c freerun clk.
pub const VIDEO_CC_MVS0C_FREERUN_CLK: u16 = 18;
/// mvs0c shift clk.
pub const VIDEO_CC_MVS0C_SHIFT_CLK: u16 = 19;
/// pll0.
pub const VIDEO_CC_PLL0: u16 = 20;
/// pll1.
pub const VIDEO_CC_PLL1: u16 = 21;
/// pll2.
pub const VIDEO_CC_PLL2: u16 = 22;
/// pll3.
pub const VIDEO_CC_PLL3: u16 = 23;
/// sleep clk (always on or unassigned).
pub const VIDEO_CC_SLEEP_CLK: u16 = 24;
/// ts xo clk (always on or unassigned).
pub const VIDEO_CC_TS_XO_CLK: u16 = 25;
/// xo clk (always on or unassigned).
pub const VIDEO_CC_XO_CLK: u16 = 26;
/// xo clk src.
pub const VIDEO_CC_XO_CLK_SRC: u16 = 27;
const VDD_0: Limits = Limits::new(Rail::Mmcx, &[(19_200_000, 56)]);
const VDD_1: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (240_000_000, 56),
        (338_000_000, 64),
        (420_000_000, 128),
        (444_000_000, 192),
        (533_000_000, 256),
        (630_000_000, 384),
        (800_000_000, 400),
        (1_000_000_000, 416),
    ],
)
.with(&[Rail::Mxc]);
const VDD_2: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (240_000_000, 56),
        (338_000_000, 64),
        (420_000_000, 128),
        (444_000_000, 192),
        (533_000_000, 256),
        (630_000_000, 384),
    ],
)
.with(&[Rail::Mxc]);
const VDD_3: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (240_000_000, 56),
        (338_000_000, 64),
        (420_000_000, 128),
        (444_000_000, 192),
        (533_000_000, 256),
        (630_000_000, 384),
        (850_000_000, 416),
    ],
)
.with(&[Rail::Mxc]);
const VDD_4: Limits = Limits::new(
    Rail::Mmcx,
    &[
        (360_000_000, 56),
        (507_000_000, 64),
        (630_000_000, 128),
        (666_000_000, 192),
        (800_000_000, 256),
        (1_104_000_000, 384),
        (1_260_000_000, 400),
        (1_260_000_000, 416),
    ],
)
.with(&[Rail::Mxc]);
const VDD_5: Limits = Limits::new(
    Rail::Mxc,
    &[
        (621_000_000, 52),
        (1_600_000_000, 56),
        (2_000_000_000, 256),
        (2_500_000_000, 384),
    ],
);
const TRIM_0: Trim = Trim {
    l: 0x12,
    cal: 0x44,
    alpha: 0xc000,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x8, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: true,
    boost: false,
};
const TRIM_1: Trim = Trim {
    l: 0x19,
    cal: 0x44,
    alpha: 0x0,
    config: [0x25c4_00e7, 0xa80_62e0, 0xf51d_ea20, 0x0],
    user: [0x8, 0x2],
    test: [0x0, 0x0, 0x0, 0x0, 0x0],
    off: true,
    boost: false,
};
const MUX_0: &[Mux] = &[Mux(0, Source::Input(Input::XoAlways))];
const MUX_1: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(VIDEO_CC_PLL1)),
];
const MUX_2: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(VIDEO_CC_PLL3)),
];
const MUX_3: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(VIDEO_CC_PLL2)),
];
const MUX_4: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(VIDEO_CC_PLL0)),
];
const RATES_0: &[Frequency] = &[Frequency::new(19_200_000, 0, 1, 0, 0)];
const RATES_1: &[Frequency] = &[
    Frequency::new(240_000_000, 1, 3, 0, 0),
    Frequency::new(338_000_000, 1, 3, 0, 0),
    Frequency::new(420_000_000, 1, 3, 0, 0),
    Frequency::new(444_000_000, 1, 3, 0, 0),
    Frequency::new(533_000_000, 1, 3, 0, 0),
    Frequency::new(630_000_000, 1, 3, 0, 0),
    Frequency::new(800_000_000, 1, 3, 0, 0),
    Frequency::new(1_000_000_000, 1, 3, 0, 0),
];
const RATES_2: &[Frequency] = &[
    Frequency::new(240_000_000, 1, 3, 0, 0),
    Frequency::new(338_000_000, 1, 3, 0, 0),
    Frequency::new(420_000_000, 1, 3, 0, 0),
    Frequency::new(444_000_000, 1, 3, 0, 0),
    Frequency::new(533_000_000, 1, 3, 0, 0),
    Frequency::new(630_000_000, 1, 3, 0, 0),
];
const RATES_3: &[Frequency] = &[
    Frequency::new(240_000_000, 1, 3, 0, 0),
    Frequency::new(338_000_000, 1, 3, 0, 0),
    Frequency::new(420_000_000, 1, 3, 0, 0),
    Frequency::new(444_000_000, 1, 3, 0, 0),
    Frequency::new(533_000_000, 1, 3, 0, 0),
    Frequency::new(630_000_000, 1, 3, 0, 0),
    Frequency::new(850_000_000, 1, 3, 0, 0),
];
const RATES_4: &[Frequency] = &[
    Frequency::new(360_000_000, 1, 1, 0, 0),
    Frequency::new(507_000_000, 1, 1, 0, 0),
    Frequency::new(630_000_000, 1, 1, 0, 0),
    Frequency::new(666_000_000, 1, 1, 0, 0),
    Frequency::new(800_000_000, 1, 1, 0, 0),
    Frequency::new(1_104_000_000, 1, 1, 0, 0),
    Frequency::new(1_260_000_000, 1, 1, 0, 0),
];
/// Descriptors indexed by hardware binding.
pub static CLOCKS: [Descriptor; 28] = [
    clock!(VIDEO_CC_AHB_CLK, Limits::NONE, Kind::Unused),
    clock!(
        VIDEO_CC_AHB_CLK_SRC,
        VDD_0,
        root(0, 0x8060, 0, true, false, MUX_0, Mode::Table, RATES_0)
    ),
    clock!(
        VIDEO_CC_MVS0_CLK,
        Limits::NONE,
        gate(0x80d0, Halt::Voted, true, Some(VIDEO_CC_MVS0_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0_CLK_SRC,
        VDD_1,
        root(1, 0x8030, 0, true, false, MUX_1, Mode::Table, RATES_1)
    ),
    clock!(
        VIDEO_CC_MVS0_FREERUN_CLK,
        Limits::NONE,
        gate(0x80e0, Halt::Poll, false, Some(VIDEO_CC_MVS0_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0_SHIFT_CLK,
        Limits::NONE,
        gate(0x81b4, Halt::Voted, true, Some(VIDEO_CC_XO_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0_VPP0_CLK,
        Limits::NONE,
        gate(0x8134, Halt::Voted, true, Some(VIDEO_CC_MVS0_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0_VPP0_FREERUN_CLK,
        Limits::NONE,
        gate(0x8144, Halt::Poll, false, Some(VIDEO_CC_MVS0_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0_VPP1_CLK,
        Limits::NONE,
        gate(0x8108, Halt::Voted, true, Some(VIDEO_CC_MVS0_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0_VPP1_FREERUN_CLK,
        Limits::NONE,
        gate(0x8118, Halt::Poll, false, Some(VIDEO_CC_MVS0_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0A_CLK,
        Limits::NONE,
        gate(0x8090, Halt::Voted, true, Some(VIDEO_CC_MVS0A_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0A_CLK_SRC,
        VDD_2,
        root(2, 0x8000, 0, true, false, MUX_2, Mode::Table, RATES_2)
    ),
    clock!(
        VIDEO_CC_MVS0A_FREERUN_CLK,
        Limits::NONE,
        gate(0x80a0, Halt::Poll, false, Some(VIDEO_CC_MVS0A_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0B_CLK,
        Limits::NONE,
        gate(0x80bc, Halt::Voted, true, Some(VIDEO_CC_MVS0B_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0B_CLK_SRC,
        VDD_3,
        root(3, 0x8018, 0, true, false, MUX_3, Mode::Table, RATES_3)
    ),
    clock!(
        VIDEO_CC_MVS0B_FREERUN_CLK,
        Limits::NONE,
        gate(0x80cc, Halt::Poll, false, Some(VIDEO_CC_MVS0B_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0C_CLK,
        Limits::NONE,
        gate(0x8164, Halt::Voted, true, Some(VIDEO_CC_MVS0C_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0C_CLK_SRC,
        VDD_4,
        root(4, 0x8048, 0, true, false, MUX_4, Mode::Table, RATES_4)
    ),
    clock!(
        VIDEO_CC_MVS0C_FREERUN_CLK,
        Limits::NONE,
        gate(0x8174, Halt::Poll, false, Some(VIDEO_CC_MVS0C_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_MVS0C_SHIFT_CLK,
        Limits::NONE,
        gate(0x81b8, Halt::Voted, true, Some(VIDEO_CC_XO_CLK_SRC))
    ),
    clock!(
        VIDEO_CC_PLL0,
        VDD_5,
        pll(0x0, None, Layout::Taycan(Some(&TRIM_0)), true, 360_000_000)
    ),
    clock!(
        VIDEO_CC_PLL1,
        VDD_5,
        pll(
            0x1000,
            None,
            Layout::Taycan(Some(&TRIM_1)),
            true,
            480_000_000
        )
    ),
    clock!(
        VIDEO_CC_PLL2,
        VDD_5,
        pll(
            0x2000,
            None,
            Layout::Taycan(Some(&TRIM_1)),
            true,
            480_000_000
        )
    ),
    clock!(
        VIDEO_CC_PLL3,
        VDD_5,
        pll(
            0x3000,
            None,
            Layout::Taycan(Some(&TRIM_1)),
            true,
            480_000_000
        )
    ),
    clock!(VIDEO_CC_SLEEP_CLK, Limits::NONE, Kind::Unused),
    clock!(VIDEO_CC_TS_XO_CLK, Limits::NONE, Kind::Unused),
    clock!(VIDEO_CC_XO_CLK, Limits::NONE, Kind::Unused),
    clock!(
        VIDEO_CC_XO_CLK_SRC,
        VDD_0,
        root(5, 0x8194, 0, false, false, MUX_0, Mode::Table, RATES_0)
    ),
];
/// Block resets.
pub mod reset {
    /// interface bcr.
    pub const VIDEO_CC_INTERFACE_BCR: u16 = 0;
    /// mvs0 bcr.
    pub const VIDEO_CC_MVS0_BCR: u16 = 1;
    /// mvs0 vpp0 bcr.
    pub const VIDEO_CC_MVS0_VPP0_BCR: u16 = 2;
    /// mvs0 vpp1 bcr.
    pub const VIDEO_CC_MVS0_VPP1_BCR: u16 = 3;
    /// mvs0a bcr.
    pub const VIDEO_CC_MVS0A_BCR: u16 = 4;
    /// mvs0c clk ares.
    pub const VIDEO_CC_MVS0C_CLK_ARES: u16 = 5;
    /// mvs0c bcr.
    pub const VIDEO_CC_MVS0C_BCR: u16 = 6;
    /// mvs0 freerun clk ares.
    pub const VIDEO_CC_MVS0_FREERUN_CLK_ARES: u16 = 7;
    /// mvs0c freerun clk ares.
    pub const VIDEO_CC_MVS0C_FREERUN_CLK_ARES: u16 = 8;
    /// xo clk ares.
    pub const VIDEO_CC_XO_CLK_ARES: u16 = 9;
}
/// Reset registers in binding order.
pub const RESETS: [usize; 10] = [
    0x8178, 0x80a4, 0x811c, 0x80f0, 0x8078, 0x8164, 0x8148, 0x80e0, 0x8174, 0x81ac,
];
/// Controller facts outside the descriptors.
pub(crate) const PROFILE: Profile = Profile {
    clocks: &CLOCKS,
    resets: &RESETS,
    ares: &[
        reset::VIDEO_CC_MVS0C_CLK_ARES,
        reset::VIDEO_CC_MVS0_FREERUN_CLK_ARES,
        reset::VIDEO_CC_MVS0C_FREERUN_CLK_ARES,
        reset::VIDEO_CC_XO_CLK_ARES,
    ],
    votes: 0,
    probe: &[
        Poke {
            offset: 0x9f24,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x8088,
            mask: 0x3e0_0000,
            value: 0x3e0_0000,
        },
        Poke {
            offset: 0x80b4,
            mask: 0x3e0_0000,
            value: 0x3e0_0000,
        },
        Poke {
            offset: 0x8100,
            mask: 0x3e0_0000,
            value: 0x3e0_0000,
        },
        Poke {
            offset: 0x812c,
            mask: 0x3e0_0000,
            value: 0x3e0_0000,
        },
        Poke {
            offset: 0x8158,
            mask: 0x3e0_0000,
            value: 0x3e0_0000,
        },
        Poke {
            offset: 0x817c,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x81bc,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x81b0,
            mask: 0x1,
            value: 0x1,
        },
        Poke {
            offset: 0x81ac,
            mask: 0x1,
            value: 0x1,
        },
    ],
    mem: &[(
        VIDEO_CC_MVS0_FREERUN_CLK,
        Memory {
            offset: 0x80e4,
            mask: 0x8,
            ack: 0x80e4,
            ack_mask: 0xc00,
        },
    )],
    kept: &[],
    crm: &[],
    window: 0x1_0000,
    canoe: true,
};
