// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2022 Samsung Electronics Co., Ltd.
// Derived from flexpmu_cal_system_zuma.h, hosted PMUCAL sequences.
//! System initialization and sleep/wakeup commands.
use crate::system::Op;
use crate::{Domain, Unit};

pub(crate) const INIT: &[Op] = &[
    Op::Write(Unit::CmuCpu0, 0x085c, 0x007f, 0x0121), // CPUCL0_HCHGEN_CLKMUX_CPU
    Op::Write(Unit::CmuCpu0, 0x0854, 0x007f, 0x0101), // CPUCL0_HCHGEN_CLKMUX_DSU
    Op::Write(Unit::CmuCpu0, 0x0864, 0x007f, 0x0101), // CPUCL0_HCHGEN_CLKMUX_BCI
    Op::Write(Unit::CmuCpu1, 0x0854, 0x007f, 0x0121), // CPUCL1_HCHGEN_CLKMUX_CPU
    Op::Write(Unit::CmuCpu2, 0x0854, 0x007f, 0x0121), // CPUCL2_HCHGEN_CLKMUX_CPU
    Op::Write(Unit::CmuTpu, 0x0860, 7, 7),            // TPU_HCHGEN_CLKMUX_LPM
    Op::Write(Unit::CmuCpu0, 0x0834, u32::MAX, 0x8000_ffff), // CPUCL0_CLKDIVSTEP_SMPL_FLT
    Op::Write(Unit::CmuCpu0, 0x0838, u32::MAX, 0x00f0_41c3), // CPUCL0_CLKDIVSTEP_CON
    Op::Write(Unit::CmuCpu0, 0x0830, u32::MAX, 0x0021_0047), // CPUCL0_CLKDIVSTEP
    Op::Write(Unit::CmuCpu1, 0x083c, u32::MAX, 0x8000_ffff), // CPUCL1_CLKDIVSTEP_SMPL_FLT
    Op::Write(Unit::CmuCpu1, 0x0834, u32::MAX, 0xc007_f8ff), // CPUCL1_CLKDIVSTEP_OCP_FLT
    Op::Write(Unit::CmuCpu1, 0x0838, u32::MAX, 0xc007_f8ff), // CPUCL1_CLKDIVSTEP_VDROOP_FLT
    Op::Write(Unit::CmuCpu1, 0x0840, u32::MAX, 0xfff0_41c0), // CPUCL1_CLKDIVSTEP_CON_HEAVY
    Op::Write(Unit::CmuCpu1, 0x0844, u32::MAX, 0x00f0_41c3), // CPUCL1_CLKDIVSTEP_CON_LIGHT
    Op::Write(Unit::CmuCpu1, 0x0830, u32::MAX, 0x0021_0447), // CPUCL1_CLKDIVSTEP
    Op::Write(Unit::CmuCpu2, 0x083c, u32::MAX, 0x8000_ffff), // CPUCL2_CLKDIVSTEP_SMPL_FLT
    Op::Write(Unit::CmuCpu2, 0x0834, u32::MAX, 0xc007_f8ff), // CPUCL2_CLKDIVSTEP_OCP_FLT
    Op::Write(Unit::CmuCpu2, 0x0838, u32::MAX, 0xc007_f8ff), // CPUCL2_CLKDIVSTEP_VDROOP_FLT
    Op::Write(Unit::CmuCpu2, 0x0840, u32::MAX, 0xfff0_41c0), // CPUCL2_CLKDIVSTEP_CON_HEAVY
    Op::Write(Unit::CmuCpu2, 0x0844, u32::MAX, 0x00f0_41c3), // CPUCL2_CLKDIVSTEP_CON_LIGHT
    Op::Write(Unit::CmuCpu2, 0x0830, u32::MAX, 0x0021_0447), // CPUCL2_CLKDIVSTEP
    Op::Write(Unit::CmuTop, 0x0850, 1, 1),            // CMU_HCHGEN_CLKMUX
    Op::Write(Unit::CmuMif0, 0x0850, 1, 1),           // MIF_HCHGEN_CLKMUX_CMUREF
    Op::Write(Unit::CmuMif1, 0x0850, 1, 1),           // MIF_HCHGEN_CLKMUX_CMUREF
    Op::Write(Unit::CmuMif2, 0x0850, 1, 1),           // MIF_HCHGEN_CLKMUX_CMUREF
    Op::Write(Unit::CmuMif3, 0x0850, 1, 1),           // MIF_HCHGEN_CLKMUX_CMUREF
    Op::Write(Unit::CmuNocl0, 0x0840, 0x003f, 1),     // NOCL0_HCHGEN_CLKMUX_CMUREF
    Op::Write(Unit::CmuNocl1a, 0x0840, 1, 1),         // NOCL1A_HCHGEN_CLKMUX_CMUREF
    Op::Write(Unit::CmuNocl1b, 0x0840, 0x003f, 1),    // NOCL1B_HCHGEN_CLKMUX_CMUREF
    Op::Write(Unit::CmuNocl2aa, 0x0840, 1, 1),        // NOCL2AA_HCHGEN_CLKMUX_CMUREF
    Op::Write(Unit::CmuNocl2ab, 0x0840, 1, 1),        // NOCL2AB_HCHGEN_CLKMUX_CMUREF
    Op::Write(Unit::CmuCpu0, 0x0824, 1, 1),           // CPUCL0_SHORTSTOP_DBG
    Op::Write(Unit::CmuCpu0, 0x0820, 1, 1),           // CPUCL0_SHORTSTOP
    Op::Write(Unit::CmuCpu1, 0x0820, 1, 1),           // CPUCL1_SHORTSTOP
    Op::Write(Unit::CmuCpu2, 0x0820, 1, 1),           // CPUCL2_SHORTSTOP
    Op::Write(Unit::CmuG3d, 0x0820, 1, 1),            // G3D_SHORTSTOP
    Op::Write(Unit::CmuMif0, 0x0820, 1, 1),           // MIF_SHORTSTOP
    Op::Write(Unit::CmuMif1, 0x0820, 1, 1),           // MIF_SHORTSTOP
    Op::Write(Unit::CmuMif2, 0x0820, 1, 1),           // MIF_SHORTSTOP
    Op::Write(Unit::CmuMif3, 0x0820, 1, 1),           // MIF_SHORTSTOP
    Op::Write(Unit::CmuNocl0, 0x0820, 1, 1),          // NOCL0_SHORTSTOP
    Op::Write(Unit::CmuAur, 0x0820, 1, 1),            // AUR_SHORTSTOP
    Op::Write(Unit::CmuTpu, 0x0820, 1, 1),            // TPU_SHORTSTOP
    Op::Write(Unit::Dmc0, 0xf240, 0x8000_0000, 0),    // PWRMGMT_BUNDLE_PwrMgmtMode2
    Op::Write(Unit::Dmc1, 0xf240, 0x8000_0000, 0),    // PWRMGMT_BUNDLE_PwrMgmtMode2
    Op::Write(Unit::Dmc2, 0xf240, 0x8000_0000, 0),    // PWRMGMT_BUNDLE_PwrMgmtMode2
    Op::Write(Unit::Dmc3, 0xf240, 0x8000_0000, 0),    // PWRMGMT_BUNDLE_PwrMgmtMode2
    Op::Write(Unit::SysApm, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysCpu0, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysCpu0, 0x010c, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN_INT
    Op::Write(Unit::SysG3d, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysDpub, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysDpuf0, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysDpuf1, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysG2d, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysGdc, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN0
    Op::Write(Unit::SysGdc, 0x0400, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN1
    Op::Write(Unit::SysGse, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMcsc, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMfc, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysRgbp, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN0
    Op::Write(Unit::SysRgbp, 0x0400, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN1
    Op::Write(Unit::SysTnr, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN0
    Op::Write(Unit::SysTnr, 0x010c, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN1
    Op::Write(Unit::SysYuvp, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysAoc, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysAur, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysBw, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysEh, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysIspfe, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysTpu, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMif0, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMif1, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMif2, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMif3, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMisc, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysNocl0, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT0_DRCG_EN
    Op::Write(Unit::SysNocl1a, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysNocl1b, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysNocl2aa, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysNocl2ab, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysHsi0, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysHsi1, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysHsi2, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysPeric0, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysPeric1, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
];

pub(crate) const EWF: &[Op] = &[
    Op::Write(Unit::CmuTop, 0x0880, 1, 1), // EARLY_WAKEUP_DPU_CTRL
    Op::Write(Unit::CmuTop, 0x0898, u32::MAX, 0x00fe), // EARLY_WAKEUP_DPU_DEST
    Op::Write(Unit::CmuTop, 0x0884, 1, 1), // EARLY_WAKEUP_ISPFE_CTRL
    Op::Write(Unit::CmuTop, 0x089c, u32::MAX, 0x00fe), // EARLY_WAKEUP_ISPFE_DEST
    Op::Write(Unit::CmuTop, 0x0888, 1, 1), // EARLY_WAKEUP_GSE_CTRL
    Op::Write(Unit::CmuTop, 0x08a0, u32::MAX, 0x04fc), // EARLY_WAKEUP_GSE_DEST
];

pub(crate) const ENTER: &[Op] = &[
    Op::Write(Unit::Interrupt, 0x0200, 1, 1), // GRP2_INTR_BID_ENABLE
    Op::Clear(1, 1),                          // GRP1_INTR_BID_CLEAR
    Op::Pmu(0x1044, 8, 8),                    // CLUSTER0_CPU0_INT_EN
];

pub(crate) const ACK: &[Op] = &[
    Op::Disarm(0),           // WAKEUP_INT_EN
    Op::Disarm(1),           // WAKEUP2_INT_EN
    Op::Clear(27, u32::MAX), // GRP27_INTR_BID_CLEAR
    Op::Clear(31, u32::MAX), // GRP31_INTR_BID_CLEAR
];

pub(crate) const EXIT: &[Op] = &[
    Op::Write(Unit::Interrupt, 0x0200, 1, 0), // GRP2_INTR_BID_ENABLE
    Op::Clear(2, 1),                          // GRP2_INTR_BID_CLEAR
    Op::Pmu(0x1044, 8, 0),                    // CLUSTER0_CPU0_INT_EN
];

pub(crate) const EARLY: &[Op] = &[
    Op::Write(Unit::Interrupt, 0x0200, 1, 0), // GRP2_INTR_BID_ENABLE
    Op::Clear(1, 1),                          // GRP1_INTR_BID_CLEAR
    Op::Pmu(0x1044, 8, 0),                    // CLUSTER0_CPU0_INT_EN
];

pub(crate) const CANCEL: &[Op] = &[
    Op::Pmu(0x3a10, 0x4000, 0), // SYSTEM_CTRL
    Op::Clear(4, 1),            // GRP4_INTR_BID_CLEAR
];

pub(crate) const RESTORE: &[Op] = &[
    Op::Write(Unit::Dmc0, 0xf240, 0x8000_0000, 0), // PWRMGMT_BUNDLE_PwrMgmtMode2
    Op::Write(Unit::Dmc1, 0xf240, 0x8000_0000, 0), // PWRMGMT_BUNDLE_PwrMgmtMode2
    Op::Write(Unit::Dmc2, 0xf240, 0x8000_0000, 0), // PWRMGMT_BUNDLE_PwrMgmtMode2
    Op::Write(Unit::Dmc3, 0xf240, 0x8000_0000, 0), // PWRMGMT_BUNDLE_PwrMgmtMode2
    Op::Write(Unit::SysApm, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysCpu0, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysCpu0, 0x010c, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN_INT
    Op::Gating(Unit::SysG3d, 0x0104, Domain::G3d), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMif0, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMif1, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMif2, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMif3, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysMisc, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Gating(Unit::SysNocl0, 0x0104, Domain::Nocl0), // BUS_COMPONENT0_DRCG_EN
    Op::Gating(Unit::SysNocl1a, 0x0104, Domain::Nocl1a), // BUS_COMPONENT_DRCG_EN
    Op::Gating(Unit::SysNocl1b, 0x0104, Domain::Nocl1b), // BUS_COMPONENT_DRCG_EN
    Op::Gating(Unit::SysNocl2aa, 0x0104, Domain::Nocl2aa), // BUS_COMPONENT_DRCG_EN
    Op::Gating(Unit::SysNocl2ab, 0x0104, Domain::Nocl2ab), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysHsi2, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysPeric0, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
    Op::Write(Unit::SysPeric1, 0x0104, u32::MAX, u32::MAX), // BUS_COMPONENT_DRCG_EN
];

pub(crate) const TOP: &[Op] = &[
    Op::Set(7),  // TOP_OUT
    Op::Set(9),  // TOP_OUT
    Op::Set(11), // TOP_OUT
    Op::Set(12), // TOP_OUT
    Op::Set(13), // TOP_OUT
    Op::Set(14), // TOP_OUT
];
