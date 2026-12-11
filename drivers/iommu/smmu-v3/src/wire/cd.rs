//! Context descriptors (IHI 0070 §5.4 "Context Descriptor"; Linux
//! `arm_smmu_make_s1_cd()`, `arm_smmu_get_cd_used()`, and the stage-1
//! `TCR`/`MAIR` that `arm_64_lpae_alloc_pgtable_s1()` computes in
//! `io-pgtable-arm.c`).

use hw::bits::Field;

use super::{ENTRY_QWORDS, get, mask, prep};

/// Bytes per CD.
pub const CD_SIZE: usize = 64;
/// `log2(CD_SIZE)`.
pub const CD_SHIFT: u8 = 6;
/// `CTXDESC_LINEAR_CDMAX`: the largest linear CD table Linux builds
/// (`ilog2(SZ_64K / sizeof(struct arm_smmu_cd))` = 10).
pub const CTXDESC_LINEAR_CDMAX: u8 = 10;

/// `CTXDESC_CD_0_TCR_T0SZ`.
pub const CTXDESC_CD_0_TCR_T0SZ: Field<u64> = Field::range(0, 6);
/// `CTXDESC_CD_0_TCR_TG0`.
pub const CTXDESC_CD_0_TCR_TG0: Field<u64> = Field::range(6, 8);
/// `CTXDESC_CD_0_TCR_IRGN0`.
pub const CTXDESC_CD_0_TCR_IRGN0: Field<u64> = Field::range(8, 10);
/// `CTXDESC_CD_0_TCR_ORGN0`.
pub const CTXDESC_CD_0_TCR_ORGN0: Field<u64> = Field::range(10, 12);
/// `CTXDESC_CD_0_TCR_SH0`.
pub const CTXDESC_CD_0_TCR_SH0: Field<u64> = Field::range(12, 14);
/// `CTXDESC_CD_0_TCR_EPD0`.
pub const CTXDESC_CD_0_TCR_EPD0: Field<u64> = Field::bit(14);
/// `CTXDESC_CD_0_ENDI`.
pub const CTXDESC_CD_0_ENDI: Field<u64> = Field::bit(15);
/// `CTXDESC_CD_0_TCR_EPD1`.
pub const CTXDESC_CD_0_TCR_EPD1: Field<u64> = Field::bit(30);
/// `CTXDESC_CD_0_V`.
pub const CTXDESC_CD_0_V: Field<u64> = Field::bit(31);
/// `CTXDESC_CD_0_TCR_IPS`.
pub const CTXDESC_CD_0_TCR_IPS: Field<u64> = Field::range(32, 35);
/// `CTXDESC_CD_0_TCR_TBI0`.
pub const CTXDESC_CD_0_TCR_TBI0: Field<u64> = Field::bit(38);
/// `CTXDESC_CD_0_AA64`.
pub const CTXDESC_CD_0_AA64: Field<u64> = Field::bit(41);
/// `CTXDESC_CD_0_TCR_HD`.
pub const CTXDESC_CD_0_TCR_HD: Field<u64> = Field::bit(42);
/// `CTXDESC_CD_0_TCR_HA`.
pub const CTXDESC_CD_0_TCR_HA: Field<u64> = Field::bit(43);
/// `CTXDESC_CD_0_S`.
pub const CTXDESC_CD_0_S: Field<u64> = Field::bit(44);
/// `CTXDESC_CD_0_R`.
pub const CTXDESC_CD_0_R: Field<u64> = Field::bit(45);
/// `CTXDESC_CD_0_A`.
pub const CTXDESC_CD_0_A: Field<u64> = Field::bit(46);
/// `CTXDESC_CD_0_ASET`.
pub const CTXDESC_CD_0_ASET: Field<u64> = Field::bit(47);
/// `CTXDESC_CD_0_ASID`.
pub const CTXDESC_CD_0_ASID: Field<u64> = Field::range(48, 64);
/// `CTXDESC_CD_1_TTB0_MASK` (bits 51:4).
pub const CTXDESC_CD_1_TTB0_MASK: u64 = 0x000f_ffff_ffff_fff0;

/// `ARM_LPAE_TCR_TG0_4K`.
pub const ARM_LPAE_TCR_TG0_4K: u8 = 0;
/// `ARM_LPAE_TCR_TG0_64K`.
pub const ARM_LPAE_TCR_TG0_64K: u8 = 1;
/// `ARM_LPAE_TCR_TG0_16K`.
pub const ARM_LPAE_TCR_TG0_16K: u8 = 2;
/// `ARM_LPAE_TCR_SH_OS`.
pub const ARM_LPAE_TCR_SH_OS: u8 = 2;
/// `ARM_LPAE_TCR_SH_IS`.
pub const ARM_LPAE_TCR_SH_IS: u8 = 3;
/// `ARM_LPAE_TCR_RGN_NC`.
pub const ARM_LPAE_TCR_RGN_NC: u8 = 0;
/// `ARM_LPAE_TCR_RGN_WBWA`.
pub const ARM_LPAE_TCR_RGN_WBWA: u8 = 1;

/// `ARM_LPAE_MAIR_ATTR_NC`.
pub const ARM_LPAE_MAIR_ATTR_NC: u64 = 0x44;
/// `ARM_LPAE_MAIR_ATTR_WBRWA`.
pub const ARM_LPAE_MAIR_ATTR_WBRWA: u64 = 0xff;
/// `ARM_LPAE_MAIR_ATTR_DEVICE`.
pub const ARM_LPAE_MAIR_ATTR_DEVICE: u64 = 0x04;
/// `ARM_LPAE_MAIR_ATTR_INC_OWBRWA`.
pub const ARM_LPAE_MAIR_ATTR_INC_OWBRWA: u64 = 0xf4;
/// `ARM_LPAE_MAIR_ATTR_IDX_NC`.
pub const ARM_LPAE_MAIR_ATTR_IDX_NC: u8 = 0;
/// `ARM_LPAE_MAIR_ATTR_IDX_CACHE`.
pub const ARM_LPAE_MAIR_ATTR_IDX_CACHE: u8 = 1;
/// `ARM_LPAE_MAIR_ATTR_IDX_DEV`.
pub const ARM_LPAE_MAIR_ATTR_IDX_DEV: u8 = 2;
/// `ARM_LPAE_MAIR_ATTR_IDX_INC_OCACHE`.
pub const ARM_LPAE_MAIR_ATTR_IDX_INC_OCACHE: u8 = 3;

/// The stage-1 `MAIR` `arm_64_lpae_alloc_pgtable_s1()` programs: NC,
/// write-back, device, inner-NC/outer-WB at indices 0..3.
pub const MAIR: u64 = ARM_LPAE_MAIR_ATTR_NC << (8 * ARM_LPAE_MAIR_ATTR_IDX_NC)
    | ARM_LPAE_MAIR_ATTR_WBRWA << (8 * ARM_LPAE_MAIR_ATTR_IDX_CACHE)
    | ARM_LPAE_MAIR_ATTR_DEVICE << (8 * ARM_LPAE_MAIR_ATTR_IDX_DEV)
    | ARM_LPAE_MAIR_ATTR_INC_OWBRWA << (8 * ARM_LPAE_MAIR_ATTR_IDX_INC_OCACHE);

/// `ARM_LPAE_TCR_PS_*` for an output address size in bits (`TCR.IPS`),
/// or `None` for a size the format cannot express.
#[inline]
#[must_use]
pub const fn ips_for_oas(oas: u8) -> Option<u8> {
    Some(match oas {
        32 => 0,
        36 => 1,
        40 => 2,
        42 => 3,
        44 => 4,
        48 => 5,
        52 => 6,
        _ => return None,
    })
}

/// The translation-control half of a stage-1 context
/// (`struct io_pgtable_cfg.arm_lpae_s1_cfg.tcr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tcr {
    /// `T0SZ` = 64 - input address size.
    pub tsz: u8,
    /// `TG0` (`ARM_LPAE_TCR_TG0_*`).
    pub tg: u8,
    /// `IRGN0`.
    pub irgn: u8,
    /// `ORGN0`.
    pub orgn: u8,
    /// `SH0`.
    pub sh: u8,
    /// `IPS` (`ARM_LPAE_TCR_PS_*`).
    pub ips: u8,
}

impl Tcr {
    /// `arm_64_lpae_alloc_pgtable_s1()` for a 4 KiB granule: walks
    /// inner-shareable write-back when the SMMU is coherent, outer-shareable
    /// non-cacheable when not. `None` for an `oas` without an `IPS` code.
    #[inline]
    #[must_use]
    pub const fn s1_4k(ias: u8, oas: u8, coherent_walk: bool) -> Option<Self> {
        let Some(ips) = ips_for_oas(oas) else {
            return None;
        };
        let (sh, rgn) = if coherent_walk {
            (ARM_LPAE_TCR_SH_IS, ARM_LPAE_TCR_RGN_WBWA)
        } else {
            (ARM_LPAE_TCR_SH_OS, ARM_LPAE_TCR_RGN_NC)
        };
        Some(Self {
            tsz: 64 - ias,
            tg: ARM_LPAE_TCR_TG0_4K,
            irgn: rgn,
            orgn: rgn,
            sh,
            ips,
        })
    }
}

/// One 64-byte context descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Cd(pub [u64; ENTRY_QWORDS]);

impl Cd {
    /// All zeroes: `V = 0`, a substream with no context.
    pub const INVALID: Self = Self([0; ENTRY_QWORDS]);

    /// `arm_smmu_make_s1_cd()`: a valid AArch64 stage-1 context, `TTB1`
    /// disabled (`EPD1`), faults recorded and aborted (`R`, `A`), ASID
    /// not shared with the CPU (`ASET`). `stall` sets `S` for a master
    /// with stalls enabled.
    #[inline]
    #[must_use]
    pub const fn s1(asid: u16, tcr: Tcr, ttb0: u64, mair: u64, stall: bool) -> Self {
        let mut q = [0u64; ENTRY_QWORDS];
        q[0] = prep(CTXDESC_CD_0_TCR_T0SZ, tcr.tsz as u64)
            | prep(CTXDESC_CD_0_TCR_TG0, tcr.tg as u64)
            | prep(CTXDESC_CD_0_TCR_IRGN0, tcr.irgn as u64)
            | prep(CTXDESC_CD_0_TCR_ORGN0, tcr.orgn as u64)
            | prep(CTXDESC_CD_0_TCR_SH0, tcr.sh as u64)
            | mask(CTXDESC_CD_0_TCR_EPD1)
            | mask(CTXDESC_CD_0_V)
            | prep(CTXDESC_CD_0_TCR_IPS, tcr.ips as u64)
            | mask(CTXDESC_CD_0_AA64)
            | prep(CTXDESC_CD_0_S, stall as u64)
            | mask(CTXDESC_CD_0_R)
            | mask(CTXDESC_CD_0_A)
            | mask(CTXDESC_CD_0_ASET)
            | prep(CTXDESC_CD_0_ASID, asid as u64);
        q[1] = ttb0 & CTXDESC_CD_1_TTB0_MASK;
        q[3] = mair;
        Self(q)
    }

    /// `V`.
    #[inline(always)]
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        get(CTXDESC_CD_0_V, self.0[0]) != 0
    }

    /// `ASID`.
    #[inline(always)]
    #[must_use]
    pub const fn asid(&self) -> u16 {
        get(CTXDESC_CD_0_ASID, self.0[0]) as u16
    }

    /// `TTB0`.
    #[inline(always)]
    #[must_use]
    pub const fn ttb0(&self) -> u64 {
        self.0[1] & CTXDESC_CD_1_TTB0_MASK
    }

    /// `T0SZ`.
    #[inline(always)]
    #[must_use]
    pub const fn t0sz(&self) -> u8 {
        get(CTXDESC_CD_0_TCR_T0SZ, self.0[0]) as u8
    }

    /// `arm_smmu_get_cd_used()`: every bit of a valid CD (less the TTB0
    /// walk fields when `EPD0` disables it), only `V` of an invalid one.
    #[must_use]
    pub const fn used(&self) -> [u64; ENTRY_QWORDS] {
        let mut u = [0u64; ENTRY_QWORDS];
        u[0] = mask(CTXDESC_CD_0_V);
        if !self.is_valid() {
            return u;
        }
        u = [!0u64; ENTRY_QWORDS];
        if get(CTXDESC_CD_0_TCR_EPD0, self.0[0]) != 0 {
            u[0] &= !(mask(CTXDESC_CD_0_TCR_T0SZ)
                | mask(CTXDESC_CD_0_TCR_TG0)
                | mask(CTXDESC_CD_0_TCR_IRGN0)
                | mask(CTXDESC_CD_0_TCR_ORGN0)
                | mask(CTXDESC_CD_0_TCR_SH0));
            u[1] &= !CTXDESC_CD_1_TTB0_MASK;
        }
        u
    }

    /// The 64 bytes the table holds.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; CD_SIZE] {
        super::qwords_to_bytes(&self.0)
    }

    /// A descriptor read back from the table.
    #[must_use]
    pub fn from_bytes(b: &[u8; CD_SIZE]) -> Self {
        Self(super::qwords_from_bytes(b))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;

    #[test]
    fn linux_values() {
        assert_eq!(MAIR, 0xf4_04_ff_44);
        let t = Tcr::s1_4k(48, 44, true).unwrap();
        assert_eq!(
            (t.tsz, t.tg, t.irgn, t.orgn, t.sh, t.ips),
            (16, 0, 1, 1, 3, 4)
        );
        let t = Tcr::s1_4k(39, 40, false).unwrap();
        assert_eq!((t.tsz, t.sh, t.irgn, t.ips), (25, 2, 0, 2));
        assert!(Tcr::s1_4k(48, 46, true).is_none());
        let cd = Cd::s1(
            5,
            Tcr::s1_4k(48, 48, true).unwrap(),
            0x4000_1000,
            MAIR,
            false,
        );
        assert!(cd.is_valid());
        assert_eq!((cd.asid(), cd.ttb0(), cd.t0sz()), (5, 0x4000_1000, 16));
        // EPD1 | V | AA64 | R | A | ASET
        let fixed = (1 << 30) | (1 << 31) | (1 << 41) | (1 << 45) | (1 << 46) | (1 << 47);
        assert_eq!(cd.0[0] & fixed, fixed);
        assert_eq!(Cd::INVALID.used()[0], 1 << 31);
    }

    proptest! {
        #[test]
        fn fields_round_trip(asid in any::<u16>(), ttb in any::<u64>(), ias in 32u8..=48, oas in prop::sample::select(vec![32u8, 36, 40, 42, 44, 48, 52])) {
            let tcr = Tcr::s1_4k(ias, oas, true).unwrap();
            let cd = Cd::s1(asid, tcr, ttb, MAIR, false);
            prop_assert_eq!(cd.asid(), asid);
            prop_assert_eq!(cd.ttb0(), ttb & CTXDESC_CD_1_TTB0_MASK);
            prop_assert_eq!(cd.t0sz(), 64 - ias);
            prop_assert_eq!(Cd::from_bytes(&cd.to_bytes()), cd);
        }
    }
}
