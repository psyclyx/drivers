//! Ordered 38.4 MHz PMA calibration and lane coefficients.
//! linux: `pcie-exynos-zuma-rc-cal.c` exynos_pcie_rc_pcie_phy_config.
//! Keep repeated writes in calibration order.
use crate::regs::pma as p;
use hw::Reg;

type Tune = (Reg<u32>, u32);

pub(super) const INITIAL: &[Tune] = &[
    (p::COMMON_0, 0x88),
    (p::COMMON_1C, 0x66),
    (p::COMMON_1F4, 0x00),
];

pub(super) const COMMON: &[Tune] = &[
    (p::COMMON_514, 0x59),
    (p::COMMON_51C, 0x11),
    (p::COMMON_62C, 0x0e),
    (p::COMMON_644, 0x22),
    (p::COMMON_688, 0x03),
    (p::COMMON_6D4, 0x28),
    (p::COMMON_788, 0x64),
    (p::COMMON_78C, 0x64),
    (p::COMMON_790, 0x50),
    (p::COMMON_794, 0x50),
    (p::COMMON_944, 0x05),
    (p::COMMON_948, 0x05),
    (p::COMMON_94C, 0x05),
    (p::COMMON_950, 0x05),
    (p::COMMON_590, 0x02),
    (p::COMMON_7F8, 0xb0),
    (p::COMMON_730, 0x08),
    (p::COMMON_344, 0xc0),
    (p::COMMON_40, 0x04),
    (p::REFCLK, 0x03),
    (p::COMMON_2D4, 0x1f),
    (p::COMMON_358, 0x10),
    (p::COMMON_18, 0x01),
    (p::COMMON_514, 0x5b),
    (p::COMMON_608, 0x0c),
    (p::COMMON_60C, 0x0f),
    (p::COMMON_610, 0x0f),
    (p::COMMON_614, 0x0f),
    (p::COMMON_618, 0x0f),
    (p::COMMON_510, 0x80),
    (p::COMMON_688, 0x03),
    (p::COMMON_644, 0x23),
    (p::COMMON_624, 0x11),
    (p::COMMON_630, 0x0f),
    (p::COMMON_6D0, 0x53),
];

pub(super) const LANE: &[Tune] = &[
    (p::LANE_1140, 0x04),
    (p::LANE_1144, 0x04),
    (p::LANE_1148, 0x04),
    (p::LANE_114C, 0x02),
    (p::LANE_1150, 0x00),
    (p::LANE_1154, 0x00),
    (p::LANE_1158, 0x00),
    (p::LANE_115C, 0x00),
    (p::LANE_12CC, 0x1c),
    (p::LANE_12DC, 0x6c),
    (p::LANE_130C, 0x29),
    (p::LANE_13B4, 0x2f),
    (p::LANE_1A64, 0x05),
    (p::LANE_1A68, 0x05),
    (p::LANE_1A84, 0x05),
    (p::LANE_1A88, 0x05),
    (p::LANE_1A98, 0x00),
    (p::LANE_1A9C, 0x00),
    (p::LANE_1AA8, 0x07),
    (p::LANE_1AB8, 0x00),
    (p::LANE_1ABC, 0x00),
    (p::LANE_1AF8, 0x90),
    (p::LANE_1B34, 0x03),
    (p::LANE_1BB0, 0x03),
    (p::LANE_1BB4, 0x03),
    (p::LANE_1BC0, 0x06),
    (p::LANE_1BC4, 0x06),
    (p::LANE_1BE8, 0x01),
    (p::LANE_1BF8, 0x04),
    (p::LANE_1C98, 0x00),
    (p::LANE_1CA4, 0x81),
];

pub(super) const DUAL_PRESET: Tune = (p::COMMON_510, 0x81);
