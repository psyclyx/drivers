// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2022 Samsung Electronics Co., Ltd.
// flexpmu_cal_local_zuma.h, pmucal_local.c and cal-if.h.
//! BLKPWR identities and runtime power domains.
use crate::{Unit, layout, retention};
/// Hardware islands in PMUCAL order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Domain {
    /// G3D.
    G3d,
    /// EMBEDDED_G3D.
    EmbeddedG3d,
    /// DPUB.
    Dpub,
    /// DPUF0.
    Dpuf0,
    /// DPUF1.
    Dpuf1,
    /// G2D.
    G2d,
    /// GDC.
    Gdc,
    /// GSE.
    Gse,
    /// MCSC.
    Mcsc,
    /// MFC.
    Mfc,
    /// RGBP.
    Rgbp,
    /// TNR.
    Tnr,
    /// YUVP.
    Yuvp,
    /// AOC.
    Aoc,
    /// AUR.
    Aur,
    /// BW.
    Bw,
    /// EH.
    Eh,
    /// ISPFE.
    Ispfe,
    /// TPU.
    Tpu,
    /// NOCL0.
    Nocl0,
    /// NOCL1A.
    Nocl1a,
    /// NOCL1B.
    Nocl1b,
    /// NOCL2AA.
    Nocl2aa,
    /// NOCL2AB.
    Nocl2ab,
    /// HSI0.
    Hsi0,
    /// HSI1.
    Hsi1,
}
impl Domain {
    /// Every local power controller in firmware index order.
    pub const ALL: &[Self] = &[
        Self::G3d,
        Self::EmbeddedG3d,
        Self::Dpub,
        Self::Dpuf0,
        Self::Dpuf1,
        Self::G2d,
        Self::Gdc,
        Self::Gse,
        Self::Mcsc,
        Self::Mfc,
        Self::Rgbp,
        Self::Tnr,
        Self::Yuvp,
        Self::Aoc,
        Self::Aur,
        Self::Bw,
        Self::Eh,
        Self::Ispfe,
        Self::Tpu,
        Self::Nocl0,
        Self::Nocl1a,
        Self::Nocl1b,
        Self::Nocl2aa,
        Self::Nocl2ab,
        Self::Hsi0,
        Self::Hsi1,
    ];
    /// Full CAL power ID.
    pub const fn cal_id(self) -> u32 {
        0xb138_0000 | self as u32
    }
    /// Decode only a CAL ID with the correct class and a populated index.
    pub const fn from_cal_id(id: u32) -> Option<Self> {
        let idx = (id & 0xffff) as usize;
        if id >> 16 == 0xb138 && idx < Self::ALL.len() {
            Some(Self::ALL[idx])
        } else {
            None
        }
    }
    /// PMU_ALIVE configuration register.
    pub const fn config(self) -> hw::Reg<u32> {
        hw::Reg::new(
            [
                0x1a80, 0x1c80, 0x1d00, 0x1d80, 0x1e00, 0x1e80, 0x1f00, 0x1f80, 0x2000, 0x2080,
                0x2100, 0x2180, 0x2200, 0x2280, 0x2300, 0x2380, 0x2400, 0x2480, 0x2500, 0x2800,
                0x2880, 0x2900, 0x2980, 0x2a00, 0x2a80, 0x2b00,
            ][self as usize],
        )
    }
    /// PMU_ALIVE status register.
    pub const fn status(self) -> hw::Reg<u32> {
        self.config().at(1, 4)
    }
    /// Clock controller paired with this domain.
    pub const fn cmu(self) -> Unit {
        [
            Unit::CmuG3d,
            Unit::CmuG3d,
            Unit::CmuDpub,
            Unit::CmuDpuf0,
            Unit::CmuDpuf1,
            Unit::CmuG2d,
            Unit::CmuGdc,
            Unit::CmuGse,
            Unit::CmuMcsc,
            Unit::CmuMfc,
            Unit::CmuRgbp,
            Unit::CmuTnr,
            Unit::CmuYuvp,
            Unit::CmuAoc,
            Unit::CmuAur,
            Unit::CmuBw,
            Unit::CmuEh,
            Unit::CmuIspfe,
            Unit::CmuTpu,
            Unit::CmuNocl0,
            Unit::CmuNocl1a,
            Unit::CmuNocl1b,
            Unit::CmuNocl2aa,
            Unit::CmuNocl2ab,
            Unit::CmuHsi0,
            Unit::CmuHsi1,
        ][self as usize]
    }
    /// Number of caller-owned 32-bit words retained across power loss.
    pub const fn words(self) -> usize {
        retention::words(layout::local(self))
    }
    /// Banks accessed by this controller.
    pub fn uses(self, unit: Unit) -> bool {
        unit == self.cmu() || layout::local(self).iter().any(|s| s.unit == unit)
    }
}
