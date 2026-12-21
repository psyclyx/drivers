// SPDX-License-Identifier: GPL-2.0-only
//! Sparse Rio sequencer corrections. Register data adapted from
//! [Linux rio_patch_lpm](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/edgetpu/rio/drivers/edgetpu/mobile-soc-gsx01.c#L653-L698),
//! Copyright (C) 2022-2023 Google LLC, GPL-2.0-only.
use crate::regs as r;
use hw::Mmio;

const HANDSHAKE_RETENTION_DVFS: [(usize, u32); 18] = [
    (190, 0x1106_1104),
    (3, 0x1005_1101),
    (13, 0x1105_1001),
    (22, 0x2200_1005),
    (28, 0x2126_1004),
    (32, 0x100b_1104),
    (33, 0x100f_2126),
    (41, 0x1009_0011),
    (135, 0x110e_100b),
    (138, 0x2125_1110),
    (164, 0x100b_1109),
    (174, 0x22b3_2125),
    (197, 0x0024_1002),
    (198, 0x0bc7_5301),
    (199, 0x0024_1102),
    (200, 0x0bc9_5001),
    (201, 0x1417_1018),
    (202, 0x0200_1118),
];
pub(crate) fn apply(regs: &impl Mmio) {
    for (index, word) in HANDSHAKE_RETENTION_DVFS {
        regs.write(r::LPM_IMEM_OPS.at(index, 4), word);
    }
    regs.write(r::PSM1_NEXT_STATE, 0);
    regs.write(r::PSM1_SEQ_ADDR, 197);
    regs.write(r::PSM1_TRIGGER_NUM, 5);
    regs.write(r::PSM1_TRIGGER_EN, 1);
    regs.write(r::TRIGGER_CSR_EVENTS_EN_5_HI, 3);
    // FRC delay correction must supersede the earlier retention word.
    regs.write(r::LPM_IMEM_OPS.at(3, 4), 0x2126_1101);
    regs.write(r::LPM_IMEM_OPS.at(4, 4), 0x1111_1005);
}
