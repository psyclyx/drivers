// SPDX-License-Identifier: GPL-2.0-only
//! Slow NoC delay values for the affected Callisto sequencer.
//!
//! The register data in this file are adapted from
//! [Linux patch_for_slow_noc_clk](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/gxp/zuma/callisto-platform.c#L83-L119),
//! Copyright (C) 2022-2025 Google LLC, GPL-2.0-only.
pub(crate) const SLOW_NOC: [(usize, u32); 24] = [
    (116, 0x1109_0011),
    (117, 0x1008_0011),
    (122, 0x007b_5302),
    (125, 0x007e_5003),
    (127, 0x0080_5002),
    (128, 0x1107_0011),
    (130, 0x0011_110e),
    (132, 0x100e_0011),
    (133, 0x1002_0011),
    (134, 0x0011_1003),
    (136, 0x0011_1106),
    (139, 0x100c_0011),
    (143, 0x1007_0011),
    (147, 0x0094_5302),
    (150, 0x0097_5003),
    (152, 0x0099_5002),
    (155, 0x1102_0011),
    (156, 0x0011_1103),
    (157, 0x0011_100e),
    (159, 0x1009_0011),
    (160, 0x0011_1106),
    (162, 0x100d_0011),
    (165, 0x100a_0011),
    (166, 0x100c_0011),
];
pub(crate) const DELAY: [u32; 2] = [0x4a, 0x0a];
