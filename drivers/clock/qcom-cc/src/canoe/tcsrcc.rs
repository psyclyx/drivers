// SPDX-License-Identifier: GPL-2.0-only
// Derived from drivers/clk/qcom/tcsrcc-canoe.c, vdd-level.h and
// include/dt-bindings/clock/qcom,tcsrcc-canoe.h.
// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
//! Canoe reference clock switches for the PHYs.
use super::{Profile, clock, gate};
use crate::tree::{Descriptor, Halt, Limits};
/// pcie 0 clkref en.
pub const TCSR_PCIE_0_CLKREF_EN: u16 = 0;
/// ufs clkref en.
pub const TCSR_UFS_CLKREF_EN: u16 = 1;
/// usb2 clkref en.
pub const TCSR_USB2_CLKREF_EN: u16 = 2;
/// usb3 clkref en.
pub const TCSR_USB3_CLKREF_EN: u16 = 3;
/// Descriptors indexed by hardware binding.
pub static CLOCKS: [Descriptor; 4] = [
    clock!(
        TCSR_PCIE_0_CLKREF_EN,
        Limits::NONE,
        gate(0x0, Halt::Delay, false, None)
    ),
    clock!(
        TCSR_UFS_CLKREF_EN,
        Limits::NONE,
        gate(0x10, Halt::Delay, false, None)
    ),
    clock!(
        TCSR_USB2_CLKREF_EN,
        Limits::NONE,
        gate(0x18, Halt::Delay, false, None)
    ),
    clock!(
        TCSR_USB3_CLKREF_EN,
        Limits::NONE,
        gate(0x8, Halt::Delay, false, None)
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
    window: 0x1c,
    canoe: true,
};
