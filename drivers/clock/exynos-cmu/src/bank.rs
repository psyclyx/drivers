// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2022 Samsung Electronics Co., Ltd.
// CMU groups from cal-if/zuma/cmucal-sfr.c.
//! Register banks, identified independently of the platform mapping.
/// Independent Zuma clock register aperture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Cmu {
    /// CMU_APM.
    Apm,
    /// CMU_BW.
    Bw,
    /// CMU_DPUB.
    Dpub,
    /// CMU_DPUF0.
    Dpuf0,
    /// CMU_DPUF1.
    Dpuf1,
    /// CMU_EH.
    Eh,
    /// CMU_G2D.
    G2d,
    /// CMU_G3D.
    G3d,
    /// CMU_GDC.
    Gdc,
    /// CMU_GSE.
    Gse,
    /// CMU_HSI0.
    Hsi0,
    /// CMU_HSI1.
    Hsi1,
    /// CMU_HSI2.
    Hsi2,
    /// CMU_ISPFE.
    Ispfe,
    /// CMU_MCSC.
    Mcsc,
    /// CMU_MFC.
    Mfc,
    /// CMU_MIF.
    Mif,
    /// CMU_MISC.
    Misc,
    /// CMU_NOCL0.
    Nocl0,
    /// CMU_NOCL1A.
    Nocl1a,
    /// CMU_NOCL1B.
    Nocl1b,
    /// CMU_NOCL2AA.
    Nocl2aa,
    /// CMU_NOCL2AB.
    Nocl2ab,
    /// CMU_PERIC0.
    Peric0,
    /// CMU_PERIC1.
    Peric1,
    /// CMU_RGBP.
    Rgbp,
    /// CMU_TNR.
    Tnr,
    /// CMU_TOP.
    Top,
    /// CMU_TPU.
    Tpu,
    /// CMU_YUVP.
    Yuvp,
    /// ETR clock control SFR, distinct from the TMC's trace register page.
    EtrSfr,
}
impl Cmu {
    /// All banks referenced by this clock provider.
    pub const ALL: &[Self] = &[
        Self::Apm,
        Self::Bw,
        Self::Dpub,
        Self::Dpuf0,
        Self::Dpuf1,
        Self::Eh,
        Self::G2d,
        Self::G3d,
        Self::Gdc,
        Self::Gse,
        Self::Hsi0,
        Self::Hsi1,
        Self::Hsi2,
        Self::Ispfe,
        Self::Mcsc,
        Self::Mfc,
        Self::Mif,
        Self::Misc,
        Self::Nocl0,
        Self::Nocl1a,
        Self::Nocl1b,
        Self::Nocl2aa,
        Self::Nocl2ab,
        Self::Peric0,
        Self::Peric1,
        Self::Rgbp,
        Self::Tnr,
        Self::Top,
        Self::Tpu,
        Self::Yuvp,
        Self::EtrSfr,
    ];
    /// Minimum byte span for the exposed clocks in this unit.
    pub const fn bytes(self) -> usize {
        match self {
            Self::EtrSfr => crate::regs::QACTIVE.offset + 4,
            Self::Apm => 0x181c,
            Self::Bw
            | Self::Dpuf0
            | Self::Dpuf1
            | Self::Eh
            | Self::Gdc
            | Self::Gse
            | Self::Mcsc
            | Self::Rgbp
            | Self::Tnr
            | Self::Yuvp => 0x1804,
            Self::Dpub => 0x3068,
            Self::G2d => 0x3044,
            Self::G3d => 0x3048,
            Self::Hsi0 => 0x30d8,
            Self::Hsi1 => 0x3088,
            Self::Hsi2 => 0x30d4,
            Self::Ispfe
            | Self::Nocl1a
            | Self::Nocl1b
            | Self::Nocl2aa
            | Self::Nocl2ab
            | Self::Tpu => 0x1808,
            Self::Mfc | Self::Top => 0x3024,
            Self::Mif | Self::Nocl0 => 0x0604,
            Self::Misc => 0x3118,
            Self::Peric0 => 0x308c,
            Self::Peric1 => 0x3058,
        }
    }
}
