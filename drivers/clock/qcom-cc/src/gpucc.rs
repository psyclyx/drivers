// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/gpucc-holi.c, vdd-level-holi.h and
// include/dt-bindings/clock/qcom,gpucc-holi.h.
// Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
//! Holi GPUCC bindings, rate tables, voltage levels and register offsets.
//!
//! The graphics core clock is half of PLL0, which is re-locked at every
//! rate change. The graphics and CX domain switches share this aperture
//! and belong to another owner.
use crate::tree::{
    Branch, Descriptor, Frequency, Halt, Init, Input, Kind, Layout, Limits, Mode, Mux, Pll, Rail,
    Root, Source,
};
/// pll0.
pub const GPU_CC_PLL0: u16 = 0;
/// pll1.
pub const GPU_CC_PLL1: u16 = 1;
/// ahb clk.
pub const GPU_CC_AHB_CLK: u16 = 2;
/// cx gfx3d clk.
pub const GPU_CC_CX_GFX3D_CLK: u16 = 3;
/// cx gfx3d slv clk.
pub const GPU_CC_CX_GFX3D_SLV_CLK: u16 = 4;
/// cx gmu clk.
pub const GPU_CC_CX_GMU_CLK: u16 = 5;
/// cx snoc dvm clk.
pub const GPU_CC_CX_SNOC_DVM_CLK: u16 = 6;
/// cxo aon clk.
pub const GPU_CC_CXO_AON_CLK: u16 = 7;
/// cxo clk.
pub const GPU_CC_CXO_CLK: u16 = 8;
/// gmu clk src.
pub const GPU_CC_GMU_CLK_SRC: u16 = 9;
/// gx cxo clk.
pub const GPU_CC_GX_CXO_CLK: u16 = 10;
/// gx gfx3d clk.
pub const GPU_CC_GX_GFX3D_CLK: u16 = 11;
/// gx gfx3d clk src.
pub const GPU_CC_GX_GFX3D_CLK_SRC: u16 = 12;
/// gx gmu clk.
pub const GPU_CC_GX_GMU_CLK: u16 = 13;
/// sleep clk.
pub const GPU_CC_SLEEP_CLK: u16 = 14;
/// Reset binding numbers.
pub mod reset {
    /// Clears a latched frequency limiter interrupt.
    pub const GPU_CC_FREQUENCY_LIMITER_IRQ_CLEAR: u16 = 0;
}
/// Block reset register offsets, ordered by reset binding.
pub const RESETS: [usize; 1] = [0x153c];
pub(crate) const VDD_PLL: Limits = Limits::new(
    Rail::Mx,
    &[
        (615_000_000, 48),
        (1_066_000_000, 128),
        (1_600_000_000, 192),
        (2_000_000_000, 256),
    ],
);
const VDD_GMU: Limits = Limits::new(Rail::Cx, &[(200_000_000, 64)]);
const GFX3D_LEVELS: &[(u32, u16)] = &[
    (253_000_000, 64),
    (355_000_000, 128),
    (430_000_000, 192),
    (565_000_000, 256),
    (650_000_000, 320),
    (800_000_000, 384),
    (875_000_000, 416),
];
// The generator is on the memory rail and its core branch on the
// graphics rail, at the same corners.
pub(crate) const VDD_GFX3D_MX: Limits = Limits::new(Rail::Mx, GFX3D_LEVELS);
pub(crate) const VDD_GFX3D_GX: Limits = Limits::new(Rail::Gx, GFX3D_LEVELS);
const GPU_CC_PLL0_INIT: Init = Init {
    l: 0x1a,
    alpha: 0x5aaa,
    cal: 0x3f,
    config: 0x2048_5699,
    config_hi: 0x2067,
    test: 0x4000_0000,
    test_hi: 0x2,
    user: 0x1,
    user_hi: 0x4805,
};
const GPU_CC_PLL1_INIT: Init = Init {
    alpha: 0xc555,
    cal: 0x3d,
    ..GPU_CC_PLL0_INIT
};
const MUX_0: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPU_CC_PLL0)),
    Mux(3, Source::Local(GPU_CC_PLL1)),
    Mux(5, Source::Input(Input::GpuGpll0)),
    Mux(6, Source::Input(Input::GpuGpll0Div)),
    Mux(7, Source::Input(Input::Test)),
];
// Even and odd outputs use a divisor of one.
const MUX_1: &[Mux] = &[
    Mux(0, Source::Input(Input::Xo)),
    Mux(1, Source::Local(GPU_CC_PLL0)),
    Mux(2, Source::Local(GPU_CC_PLL0)),
    Mux(3, Source::Local(GPU_CC_PLL1)),
    Mux(4, Source::Local(GPU_CC_PLL1)),
    Mux(5, Source::Input(Input::GpuGpll0)),
    Mux(7, Source::Input(Input::Test)),
];
const FTBL_GPU_CC_GMU_CLK_SRC: &[Frequency] = &[Frequency::new(200_000_000, 6, 2, 0, 0)];
const FTBL_GPU_CC_GX_GFX3D_CLK_SRC: &[Frequency] = &[
    Frequency::new(253_000_000, 1, 3, 0, 0),
    Frequency::new(355_000_000, 1, 3, 0, 0),
    Frequency::new(430_000_000, 1, 3, 0, 0),
    Frequency::new(565_000_000, 1, 3, 0, 0),
    Frequency::new(650_000_000, 1, 3, 0, 0),
    Frequency::new(800_000_000, 1, 3, 0, 0),
    Frequency::new(875_000_000, 1, 3, 0, 0),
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
pub static CLOCKS: [Descriptor; 15] = [
    clock!(
        GPU_CC_PLL0,
        VDD_PLL,
        Kind::Pll(Pll {
            base: 0x0,
            vote: None,
            layout: Layout::Fabia,
            variable: true,
            nominal: 506_000_000,
            init: Some(&GPU_CC_PLL0_INIT)
        })
    ),
    clock!(
        GPU_CC_PLL1,
        VDD_PLL,
        Kind::Pll(Pll {
            base: 0x100,
            vote: None,
            layout: Layout::Fabia,
            variable: true,
            nominal: 514_000_000,
            init: Some(&GPU_CC_PLL1_INIT)
        })
    ),
    clock!(
        GPU_CC_AHB_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1078,
            bit: 0,
            halt: 0x1078,
            check: Halt::Delay,
            hwcg: false,
            critical: true,
            parent: None
        })
    ),
    clock!(
        GPU_CC_CX_GFX3D_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x10a4,
            bit: 0,
            halt: 0x10a4,
            check: Halt::Delay,
            hwcg: false,
            critical: false,
            parent: Some(GPU_CC_GX_GFX3D_CLK_SRC)
        })
    ),
    clock!(
        GPU_CC_CX_GFX3D_SLV_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x10a8,
            bit: 0,
            halt: 0x10a8,
            check: Halt::Delay,
            hwcg: false,
            critical: false,
            parent: Some(GPU_CC_GX_GFX3D_CLK_SRC)
        })
    ),
    clock!(
        GPU_CC_CX_GMU_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1098,
            bit: 0,
            halt: 0x1098,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GPU_CC_GMU_CLK_SRC)
        })
    ),
    clock!(
        GPU_CC_CX_SNOC_DVM_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x108c,
            bit: 0,
            halt: 0x108c,
            check: Halt::Delay,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GPU_CC_CXO_AON_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1004,
            bit: 0,
            halt: 0x1004,
            check: Halt::Delay,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GPU_CC_CXO_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x109c,
            bit: 0,
            halt: 0x109c,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
    clock!(
        GPU_CC_GMU_CLK_SRC,
        VDD_GMU,
        Kind::Root(Root {
            slot: 0,
            cmd: 0x1120,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: true,
            mux: MUX_0,
            mode: Mode::Table,
            rates: FTBL_GPU_CC_GMU_CLK_SRC
        })
    ),
    clock!(
        GPU_CC_GX_CXO_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1060,
            bit: 0,
            halt: 0x1060,
            check: Halt::Delay,
            hwcg: false,
            critical: true,
            parent: None
        })
    ),
    clock!(
        GPU_CC_GX_GFX3D_CLK,
        VDD_GFX3D_GX,
        Kind::Branch(Branch {
            offset: 0x1054,
            bit: 0,
            halt: 0x1054,
            check: Halt::Delay,
            hwcg: false,
            critical: false,
            parent: Some(GPU_CC_GX_GFX3D_CLK_SRC)
        })
    ),
    clock!(
        GPU_CC_GX_GFX3D_CLK_SRC,
        VDD_GFX3D_MX,
        Kind::Root(Root {
            slot: 1,
            cmd: 0x101c,
            mnd: 0,
            safe: true,
            dfs: false,
            propagate: true,
            mux: MUX_1,
            mode: Mode::Table,
            rates: FTBL_GPU_CC_GX_GFX3D_CLK_SRC
        })
    ),
    clock!(
        GPU_CC_GX_GMU_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1064,
            bit: 0,
            halt: 0x1064,
            check: Halt::Poll,
            hwcg: false,
            critical: false,
            parent: Some(GPU_CC_GMU_CLK_SRC)
        })
    ),
    clock!(
        GPU_CC_SLEEP_CLK,
        Limits::NONE,
        Kind::Branch(Branch {
            offset: 0x1090,
            bit: 0,
            halt: 0x1090,
            check: Halt::Voted,
            hwcg: false,
            critical: false,
            parent: None
        })
    ),
];
