// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2022 Samsung Electronics Co., Ltd.
// Banks used by flexpmu_cal_{local,system}_zuma.h.
//! Symbolic auxiliary windows. PMU_ALIVE is provided separately.
/// One non-PMU mapping. DMC banks contain the memory power-management bundle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Unit {
    /// CMU_AOC.
    CmuAoc,
    /// CMU_APM.
    CmuApm,
    /// CMU_AUR.
    CmuAur,
    /// CMU_BW.
    CmuBw,
    /// CMU_CPU0.
    CmuCpu0,
    /// CMU_CPU1.
    CmuCpu1,
    /// CMU_CPU2.
    CmuCpu2,
    /// CMU_DPUB.
    CmuDpub,
    /// CMU_DPUF0.
    CmuDpuf0,
    /// CMU_DPUF1.
    CmuDpuf1,
    /// CMU_EH.
    CmuEh,
    /// CMU_G2D.
    CmuG2d,
    /// CMU_G3D.
    CmuG3d,
    /// CMU_GDC.
    CmuGdc,
    /// CMU_GSE.
    CmuGse,
    /// CMU_HSI0.
    CmuHsi0,
    /// CMU_HSI1.
    CmuHsi1,
    /// CMU_HSI2.
    CmuHsi2,
    /// CMU_ISPFE.
    CmuIspfe,
    /// CMU_MCSC.
    CmuMcsc,
    /// CMU_MFC.
    CmuMfc,
    /// CMU_MIF0.
    CmuMif0,
    /// CMU_MIF1.
    CmuMif1,
    /// CMU_MIF2.
    CmuMif2,
    /// CMU_MIF3.
    CmuMif3,
    /// CMU_MISC.
    CmuMisc,
    /// CMU_NOCL0.
    CmuNocl0,
    /// CMU_NOCL1A.
    CmuNocl1a,
    /// CMU_NOCL1B.
    CmuNocl1b,
    /// CMU_NOCL2AA.
    CmuNocl2aa,
    /// CMU_NOCL2AB.
    CmuNocl2ab,
    /// CMU_PERIC0.
    CmuPeric0,
    /// CMU_PERIC1.
    CmuPeric1,
    /// CMU_RGBP.
    CmuRgbp,
    /// CMU_TNR.
    CmuTnr,
    /// CMU_TOP.
    CmuTop,
    /// CMU_TPU.
    CmuTpu,
    /// CMU_YUVP.
    CmuYuvp,
    /// DMC_0.
    Dmc0,
    /// DMC_1.
    Dmc1,
    /// DMC_2.
    Dmc2,
    /// DMC_3.
    Dmc3,
    /// INTERRUPT.
    Interrupt,
    /// SYS_AOC.
    SysAoc,
    /// SYS_APM.
    SysApm,
    /// SYS_AUR.
    SysAur,
    /// SYS_BW.
    SysBw,
    /// SYS_CPU0.
    SysCpu0,
    /// SYS_DPUB.
    SysDpub,
    /// SYS_DPUF0.
    SysDpuf0,
    /// SYS_DPUF1.
    SysDpuf1,
    /// SYS_EH.
    SysEh,
    /// SYS_G2D.
    SysG2d,
    /// SYS_G3D.
    SysG3d,
    /// SYS_GDC.
    SysGdc,
    /// SYS_GSE.
    SysGse,
    /// SYS_HSI0.
    SysHsi0,
    /// SYS_HSI1.
    SysHsi1,
    /// SYS_HSI2.
    SysHsi2,
    /// SYS_ISPFE.
    SysIspfe,
    /// SYS_MCSC.
    SysMcsc,
    /// SYS_MFC.
    SysMfc,
    /// SYS_MIF0.
    SysMif0,
    /// SYS_MIF1.
    SysMif1,
    /// SYS_MIF2.
    SysMif2,
    /// SYS_MIF3.
    SysMif3,
    /// SYS_MISC.
    SysMisc,
    /// SYS_NOCL0.
    SysNocl0,
    /// SYS_NOCL1A.
    SysNocl1a,
    /// SYS_NOCL1B.
    SysNocl1b,
    /// SYS_NOCL2AA.
    SysNocl2aa,
    /// SYS_NOCL2AB.
    SysNocl2ab,
    /// SYS_PERIC0.
    SysPeric0,
    /// SYS_PERIC1.
    SysPeric1,
    /// SYS_RGBP.
    SysRgbp,
    /// SYS_TNR.
    SysTnr,
    /// SYS_TPU.
    SysTpu,
    /// SYS_YUVP.
    SysYuvp,
}
impl Unit {
    /// All independent register windows.
    pub const ALL: &[Self] = &[
        Self::CmuAoc,
        Self::CmuApm,
        Self::CmuAur,
        Self::CmuBw,
        Self::CmuCpu0,
        Self::CmuCpu1,
        Self::CmuCpu2,
        Self::CmuDpub,
        Self::CmuDpuf0,
        Self::CmuDpuf1,
        Self::CmuEh,
        Self::CmuG2d,
        Self::CmuG3d,
        Self::CmuGdc,
        Self::CmuGse,
        Self::CmuHsi0,
        Self::CmuHsi1,
        Self::CmuHsi2,
        Self::CmuIspfe,
        Self::CmuMcsc,
        Self::CmuMfc,
        Self::CmuMif0,
        Self::CmuMif1,
        Self::CmuMif2,
        Self::CmuMif3,
        Self::CmuMisc,
        Self::CmuNocl0,
        Self::CmuNocl1a,
        Self::CmuNocl1b,
        Self::CmuNocl2aa,
        Self::CmuNocl2ab,
        Self::CmuPeric0,
        Self::CmuPeric1,
        Self::CmuRgbp,
        Self::CmuTnr,
        Self::CmuTop,
        Self::CmuTpu,
        Self::CmuYuvp,
        Self::Dmc0,
        Self::Dmc1,
        Self::Dmc2,
        Self::Dmc3,
        Self::Interrupt,
        Self::SysAoc,
        Self::SysApm,
        Self::SysAur,
        Self::SysBw,
        Self::SysCpu0,
        Self::SysDpub,
        Self::SysDpuf0,
        Self::SysDpuf1,
        Self::SysEh,
        Self::SysG2d,
        Self::SysG3d,
        Self::SysGdc,
        Self::SysGse,
        Self::SysHsi0,
        Self::SysHsi1,
        Self::SysHsi2,
        Self::SysIspfe,
        Self::SysMcsc,
        Self::SysMfc,
        Self::SysMif0,
        Self::SysMif1,
        Self::SysMif2,
        Self::SysMif3,
        Self::SysMisc,
        Self::SysNocl0,
        Self::SysNocl1a,
        Self::SysNocl1b,
        Self::SysNocl2aa,
        Self::SysNocl2ab,
        Self::SysPeric0,
        Self::SysPeric1,
        Self::SysRgbp,
        Self::SysTnr,
        Self::SysTpu,
        Self::SysYuvp,
    ];
    /// Required byte span, excluding unused portions of the aperture.
    pub const fn bytes(self) -> usize {
        match self {
            Self::SysAoc
            | Self::SysApm
            | Self::SysHsi2
            | Self::SysMif0
            | Self::SysMif1
            | Self::SysMif2
            | Self::SysMif3
            | Self::SysMisc
            | Self::SysPeric0
            | Self::SysPeric1 => 0x0108,
            Self::SysAur
            | Self::SysBw
            | Self::SysDpub
            | Self::SysDpuf0
            | Self::SysDpuf1
            | Self::SysEh
            | Self::SysG2d
            | Self::SysG3d
            | Self::SysGse
            | Self::SysHsi0
            | Self::SysHsi1
            | Self::SysIspfe
            | Self::SysMcsc
            | Self::SysMfc
            | Self::SysNocl0
            | Self::SysNocl1a
            | Self::SysNocl1b
            | Self::SysNocl2aa
            | Self::SysNocl2ab
            | Self::SysTpu
            | Self::SysYuvp => 0x010c,
            Self::SysCpu0 | Self::SysTnr => 0x0110,
            Self::SysGdc | Self::SysRgbp => 0x0404,
            Self::CmuAoc => 0x0804,
            Self::CmuMif0 | Self::CmuMif1 | Self::CmuMif2 | Self::CmuMif3 => 0x0854,
            Self::CmuCpu1 | Self::CmuCpu2 => 0x0858,
            Self::CmuCpu0 => 0x0868,
            Self::Interrupt => 0x1f10,
            Self::CmuTop => 0x3024,
            Self::CmuBw => 0x704c,
            Self::CmuMfc => 0x7050,
            Self::CmuPeric1 => 0x7058,
            Self::CmuEh | Self::CmuGse => 0x7064,
            Self::CmuYuvp => 0x7074,
            Self::CmuPeric0 => 0x708c,
            Self::CmuG2d | Self::CmuMcsc => 0x70a0,
            Self::CmuAur | Self::CmuTpu => 0x70a8,
            Self::CmuDpuf1 => 0x70b0,
            Self::CmuG3d => 0x70bc,
            Self::CmuDpuf0 => 0x70c0,
            Self::CmuHsi1 => 0x70c8,
            Self::CmuHsi2 | Self::CmuIspfe => 0x70d4,
            Self::CmuHsi0 => 0x70d8,
            Self::CmuGdc => 0x70ec,
            Self::CmuDpub => 0x70f4,
            Self::CmuNocl1b => 0x70f8,
            Self::CmuNocl2ab => 0x710c,
            Self::CmuMisc => 0x7118,
            Self::CmuRgbp | Self::CmuTnr => 0x7120,
            Self::CmuNocl2aa => 0x713c,
            Self::CmuNocl1a => 0x717c,
            Self::CmuApm => 0x7184,
            Self::CmuNocl0 => 0x72bc,
            Self::Dmc0 | Self::Dmc1 | Self::Dmc2 | Self::Dmc3 => 0xf244,
        }
    }
}
