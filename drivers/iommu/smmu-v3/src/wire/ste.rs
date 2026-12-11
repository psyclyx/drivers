//! Stream table entries and level-1 stream table descriptors (IHI 0070
//! §5.2 "Stream Table Entry", §3.3.2 "Multi-level Stream tables"; Linux
//! `arm_smmu_make_abort_ste()`, `arm_smmu_make_bypass_ste()`,
//! `arm_smmu_make_cdtable_ste()`, `arm_smmu_make_s2_domain_ste()`,
//! `arm_smmu_get_ste_used()`, `arm_smmu_get_ste_update_safe()`,
//! `arm_smmu_write_strtab_l1_desc()`).

use hw::bits::Field;

use super::{ENTRY_QWORDS, get, mask, prep};

/// Bytes per STE.
pub const STE_SIZE: usize = 64;
/// `log2(STE_SIZE)`.
pub const STE_SHIFT: u8 = 6;

/// `STRTAB_SPLIT`: SID bits resolved by a level-2 table (256 STEs, one
/// PCI bus).
pub const STRTAB_SPLIT: u8 = 8;
/// `STRTAB_NUM_L2_STES`.
pub const STRTAB_NUM_L2_STES: u32 = 1 << STRTAB_SPLIT;
/// `STRTAB_MAX_L1_ENTRIES`.
pub const STRTAB_MAX_L1_ENTRIES: u32 = 1 << 17;
/// `STRTAB_L1_DESC_SPAN`.
pub const STRTAB_L1_DESC_SPAN: Field<u64> = Field::range(0, 5);
/// `STRTAB_L1_DESC_L2PTR_MASK` (bits 51:6).
pub const STRTAB_L1_DESC_L2PTR_MASK: u64 = 0x000f_ffff_ffff_ffc0;

/// `STRTAB_STE_0_V`.
pub const STRTAB_STE_0_V: Field<u64> = Field::bit(0);
/// `STRTAB_STE_0_CFG`.
pub const STRTAB_STE_0_CFG: Field<u64> = Field::range(1, 4);
/// `STRTAB_STE_0_CFG_ABORT`.
pub const STRTAB_STE_0_CFG_ABORT: u64 = 0;
/// `STRTAB_STE_0_CFG_BYPASS`.
pub const STRTAB_STE_0_CFG_BYPASS: u64 = 4;
/// `STRTAB_STE_0_CFG_S1_TRANS`.
pub const STRTAB_STE_0_CFG_S1_TRANS: u64 = 5;
/// `STRTAB_STE_0_CFG_S2_TRANS`.
pub const STRTAB_STE_0_CFG_S2_TRANS: u64 = 6;
/// `STRTAB_STE_0_CFG_NESTED`.
pub const STRTAB_STE_0_CFG_NESTED: u64 = 7;
/// `STRTAB_STE_0_S1FMT`.
pub const STRTAB_STE_0_S1FMT: Field<u64> = Field::range(4, 6);
/// `STRTAB_STE_0_S1FMT_LINEAR`.
pub const STRTAB_STE_0_S1FMT_LINEAR: u64 = 0;
/// `STRTAB_STE_0_S1FMT_64K_L2`.
pub const STRTAB_STE_0_S1FMT_64K_L2: u64 = 2;
/// `STRTAB_STE_0_S1CTXPTR_MASK` (bits 51:6).
pub const STRTAB_STE_0_S1CTXPTR_MASK: u64 = 0x000f_ffff_ffff_ffc0;
/// `STRTAB_STE_0_S1CDMAX`.
pub const STRTAB_STE_0_S1CDMAX: Field<u64> = Field::range(59, 64);

/// `STRTAB_STE_1_S1DSS`.
pub const STRTAB_STE_1_S1DSS: Field<u64> = Field::range(0, 2);
/// `STRTAB_STE_1_S1CIR`.
pub const STRTAB_STE_1_S1CIR: Field<u64> = Field::range(2, 4);
/// `STRTAB_STE_1_S1COR`.
pub const STRTAB_STE_1_S1COR: Field<u64> = Field::range(4, 6);
/// `STRTAB_STE_1_S1CSH`.
pub const STRTAB_STE_1_S1CSH: Field<u64> = Field::range(6, 8);
/// `STRTAB_STE_1_S1C_CACHE_WBRA`.
pub const STRTAB_STE_1_S1C_CACHE_WBRA: u64 = 1;
/// `STRTAB_STE_1_MEV`.
pub const STRTAB_STE_1_MEV: Field<u64> = Field::bit(19);
/// `STRTAB_STE_1_S2FWB`.
pub const STRTAB_STE_1_S2FWB: Field<u64> = Field::bit(25);
/// `STRTAB_STE_1_S1STALLD`.
pub const STRTAB_STE_1_S1STALLD: Field<u64> = Field::bit(27);
/// `STRTAB_STE_1_EATS`.
pub const STRTAB_STE_1_EATS: Field<u64> = Field::range(28, 30);
/// `STRTAB_STE_1_EATS_TRANS`.
pub const STRTAB_STE_1_EATS_TRANS: u64 = 1;
/// `STRTAB_STE_1_EATS_S1CHK`.
pub const STRTAB_STE_1_EATS_S1CHK: u64 = 2;
/// `STRTAB_STE_1_STRW`.
pub const STRTAB_STE_1_STRW: Field<u64> = Field::range(30, 32);
/// `STRTAB_STE_1_STRW_NSEL1`.
pub const STRTAB_STE_1_STRW_NSEL1: u64 = 0;
/// `STRTAB_STE_1_STRW_EL2`.
pub const STRTAB_STE_1_STRW_EL2: u64 = 2;
/// `STRTAB_STE_1_SHCFG`.
pub const STRTAB_STE_1_SHCFG: Field<u64> = Field::range(44, 46);
/// `STRTAB_STE_1_SHCFG_INCOMING`.
pub const STRTAB_STE_1_SHCFG_INCOMING: u64 = 1;
/// `STRTAB_STE_1_INSTCFG`.
pub const STRTAB_STE_1_INSTCFG: Field<u64> = Field::range(50, 52);
/// `STRTAB_STE_1_INSTCFG_DATA`.
pub const STRTAB_STE_1_INSTCFG_DATA: u64 = 2;

/// `STRTAB_STE_2_S2VMID`.
pub const STRTAB_STE_2_S2VMID: Field<u64> = Field::range(0, 16);
/// `STRTAB_STE_2_VTCR`.
pub const STRTAB_STE_2_VTCR: Field<u64> = Field::range(32, 51);
/// `STRTAB_STE_2_S2AA64`.
pub const STRTAB_STE_2_S2AA64: Field<u64> = Field::bit(51);
/// `STRTAB_STE_2_S2ENDI`.
pub const STRTAB_STE_2_S2ENDI: Field<u64> = Field::bit(52);
/// `STRTAB_STE_2_S2PTW`.
pub const STRTAB_STE_2_S2PTW: Field<u64> = Field::bit(54);
/// `STRTAB_STE_2_S2S`.
pub const STRTAB_STE_2_S2S: Field<u64> = Field::bit(57);
/// `STRTAB_STE_2_S2R`.
pub const STRTAB_STE_2_S2R: Field<u64> = Field::bit(58);
/// `STRTAB_STE_3_S2TTB_MASK` (bits 51:4).
pub const STRTAB_STE_3_S2TTB_MASK: u64 = 0x000f_ffff_ffff_fff0;

/// `ARM_SMMU_SH_ISH`.
const SH_ISH: u64 = 3;

/// What a stage-1 STE does with transactions that carry no substream id
/// (`STRTAB_STE_1_S1DSS_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum S1Dss {
    /// `TERMINATE`: abort them.
    Terminate = 0,
    /// `BYPASS`: let them through untranslated.
    Bypass = 1,
    /// `SSID0`: translate them with context descriptor 0.
    Ssid0 = 2,
}

/// The SMMU features and options an STE's encoding depends on, resolved
/// once from the ID registers and the quirk options.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StreamOpts {
    /// `ARM_SMMU_FEAT_ATTR_TYPES_OVR`: set `SHCFG` to "use incoming".
    pub attr_types_ovr: bool,
    /// `ARM_SMMU_FEAT_STALLS` without stalls enabled for the master:
    /// set `S1STALLD`.
    pub s1stalld: bool,
    /// `ARM_SMMU_OPT_OVR_INSTCFG_DATA`: force data accesses.
    pub instcfg_data: bool,
    /// `ARM_SMMU_FEAT_E2H`: the stream world is EL2-E2H, not NS-EL1.
    pub e2h: bool,
}

/// Where a stage-1 STE finds its context descriptors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CdTablePtr {
    /// Bus address of the CD table (or of its level-1 table).
    pub addr: u64,
    /// `S1Fmt`: `STRTAB_STE_0_S1FMT_LINEAR` or `_64K_L2`.
    pub s1fmt: u8,
    /// `S1CDMax`: log2 of the number of context descriptors.
    pub s1cdmax: u8,
}

/// The stage-2 half of an STE (`struct arm_smmu_s2_cfg` plus the
/// `io_pgtable` stage-2 `vtcr`/`vttbr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct S2Cfg {
    /// `S2VMID`.
    pub vmid: u16,
    /// The 19-bit `VTCR` field (`S2T0SZ`, `S2SL0`, `S2IR0`, `S2OR0`,
    /// `S2SH0`, `S2TG`, `S2PS`).
    pub vtcr: u64,
    /// `S2TTB`.
    pub vttbr: u64,
    /// `IO_PGTABLE_QUIRK_ARM_S2FWB`.
    pub fwb: bool,
    /// The master has stalls enabled (`S2S`).
    pub stall: bool,
}

/// One 64-byte stream table entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Ste(pub [u64; ENTRY_QWORDS]);

impl Ste {
    /// All zeroes: `V = 0`, the SMMU treats the stream as invalid
    /// (`C_BAD_STE`).
    pub const INVALID: Self = Self([0; ENTRY_QWORDS]);

    /// `arm_smmu_make_abort_ste()`: valid, `Config = abort`.
    #[inline]
    #[must_use]
    pub const fn abort() -> Self {
        let mut q = [0; ENTRY_QWORDS];
        q[0] = mask(STRTAB_STE_0_V) | prep(STRTAB_STE_0_CFG, STRTAB_STE_0_CFG_ABORT);
        Self(q)
    }

    /// `arm_smmu_make_bypass_ste()`: valid, `Config = bypass`.
    #[inline]
    #[must_use]
    pub const fn bypass(o: &StreamOpts) -> Self {
        let mut q = [0; ENTRY_QWORDS];
        q[0] = mask(STRTAB_STE_0_V) | prep(STRTAB_STE_0_CFG, STRTAB_STE_0_CFG_BYPASS);
        if o.attr_types_ovr {
            q[1] = prep(STRTAB_STE_1_SHCFG, STRTAB_STE_1_SHCFG_INCOMING);
        }
        Self(q)
    }

    /// `arm_smmu_make_cdtable_ste()`: stage-1 translation through the CD
    /// table at `cd`; `ats` sets `EATS = trans`.
    #[inline]
    #[must_use]
    pub const fn cdtable(cd: CdTablePtr, s1dss: S1Dss, ats: bool, o: &StreamOpts) -> Self {
        let mut q = [0; ENTRY_QWORDS];
        q[0] = mask(STRTAB_STE_0_V)
            | prep(STRTAB_STE_0_CFG, STRTAB_STE_0_CFG_S1_TRANS)
            | prep(STRTAB_STE_0_S1FMT, cd.s1fmt as u64)
            | (cd.addr & STRTAB_STE_0_S1CTXPTR_MASK)
            | prep(STRTAB_STE_0_S1CDMAX, cd.s1cdmax as u64);
        q[1] = prep(STRTAB_STE_1_S1DSS, s1dss as u64)
            | prep(STRTAB_STE_1_S1CIR, STRTAB_STE_1_S1C_CACHE_WBRA)
            | prep(STRTAB_STE_1_S1COR, STRTAB_STE_1_S1C_CACHE_WBRA)
            | prep(STRTAB_STE_1_S1CSH, SH_ISH)
            | prep(STRTAB_STE_1_S1STALLD, o.s1stalld as u64)
            | prep(
                STRTAB_STE_1_EATS,
                if ats { STRTAB_STE_1_EATS_TRANS } else { 0 },
            )
            | prep(
                STRTAB_STE_1_INSTCFG,
                if o.instcfg_data {
                    STRTAB_STE_1_INSTCFG_DATA
                } else {
                    0
                },
            );
        if o.attr_types_ovr && matches!(s1dss, S1Dss::Bypass) {
            q[1] |= prep(STRTAB_STE_1_SHCFG, STRTAB_STE_1_SHCFG_INCOMING);
        }
        if o.e2h {
            q[1] |= prep(STRTAB_STE_1_STRW, STRTAB_STE_1_STRW_EL2);
        } else {
            // "VMID 0 is reserved for stage-2 bypass EL1 STEs"
            q[1] |= prep(STRTAB_STE_1_STRW, STRTAB_STE_1_STRW_NSEL1);
            q[2] = prep(STRTAB_STE_2_S2VMID, 0);
        }
        Self(q)
    }

    /// `arm_smmu_make_s2_domain_ste()`: stage-2 translation (little-endian
    /// tables, `S2PTW`, `S2R` set as Linux sets them).
    #[inline]
    #[must_use]
    pub const fn s2(s2: S2Cfg, ats: bool, o: &StreamOpts) -> Self {
        let mut q = [0; ENTRY_QWORDS];
        q[0] = mask(STRTAB_STE_0_V) | prep(STRTAB_STE_0_CFG, STRTAB_STE_0_CFG_S2_TRANS);
        q[1] = prep(
            STRTAB_STE_1_EATS,
            if ats { STRTAB_STE_1_EATS_TRANS } else { 0 },
        ) | prep(
            STRTAB_STE_1_INSTCFG,
            if o.instcfg_data {
                STRTAB_STE_1_INSTCFG_DATA
            } else {
                0
            },
        ) | prep(STRTAB_STE_1_S2FWB, s2.fwb as u64);
        if o.attr_types_ovr {
            q[1] |= prep(STRTAB_STE_1_SHCFG, STRTAB_STE_1_SHCFG_INCOMING);
        }
        q[2] = prep(STRTAB_STE_2_S2VMID, s2.vmid as u64)
            | prep(STRTAB_STE_2_VTCR, s2.vtcr)
            | mask(STRTAB_STE_2_S2AA64)
            | mask(STRTAB_STE_2_S2PTW)
            | prep(STRTAB_STE_2_S2S, s2.stall as u64)
            | mask(STRTAB_STE_2_S2R);
        q[3] = s2.vttbr & STRTAB_STE_3_S2TTB_MASK;
        Self(q)
    }

    /// `V`.
    #[inline(always)]
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        get(STRTAB_STE_0_V, self.0[0]) != 0
    }

    /// `Config` (`STRTAB_STE_0_CFG_*`).
    #[inline(always)]
    #[must_use]
    pub const fn config(&self) -> u64 {
        get(STRTAB_STE_0_CFG, self.0[0])
    }

    /// `S1ContextPtr`.
    #[inline(always)]
    #[must_use]
    pub const fn s1_context_ptr(&self) -> u64 {
        self.0[0] & STRTAB_STE_0_S1CTXPTR_MASK
    }

    /// `S1CDMax`.
    #[inline(always)]
    #[must_use]
    pub const fn s1cdmax(&self) -> u8 {
        get(STRTAB_STE_0_S1CDMAX, self.0[0]) as u8
    }

    /// `S1DSS`.
    #[inline(always)]
    #[must_use]
    pub const fn s1dss(&self) -> u64 {
        get(STRTAB_STE_1_S1DSS, self.0[1])
    }

    /// `arm_smmu_get_ste_used()`: the bits the SMMU reads for this entry's
    /// configuration. Bits outside it may change without the hardware
    /// noticing.
    #[must_use]
    pub const fn used(&self) -> [u64; ENTRY_QWORDS] {
        let mut u = [0u64; ENTRY_QWORDS];
        u[0] = mask(STRTAB_STE_0_V);
        if !self.is_valid() {
            return u;
        }
        u[0] |= mask(STRTAB_STE_0_CFG);
        let cfg = self.config();
        // S1 translates
        if cfg & 1 != 0 {
            u[0] |=
                mask(STRTAB_STE_0_S1FMT) | STRTAB_STE_0_S1CTXPTR_MASK | mask(STRTAB_STE_0_S1CDMAX);
            u[1] |= mask(STRTAB_STE_1_S1DSS)
                | mask(STRTAB_STE_1_S1CIR)
                | mask(STRTAB_STE_1_S1COR)
                | mask(STRTAB_STE_1_S1CSH)
                | mask(STRTAB_STE_1_S1STALLD)
                | mask(STRTAB_STE_1_STRW)
                | mask(STRTAB_STE_1_EATS)
                | mask(STRTAB_STE_1_MEV)
                | mask(STRTAB_STE_1_INSTCFG);
            u[2] |= mask(STRTAB_STE_2_S2VMID);
            // "13.5 Summary of attribute/permission configuration fields"
            if self.s1dss() == S1Dss::Bypass as u64 {
                u[1] |= mask(STRTAB_STE_1_SHCFG);
            }
        }
        // S2 translates
        if cfg & 2 != 0 {
            u[1] |= mask(STRTAB_STE_1_S2FWB)
                | mask(STRTAB_STE_1_EATS)
                | mask(STRTAB_STE_1_SHCFG)
                | mask(STRTAB_STE_1_MEV)
                | mask(STRTAB_STE_1_INSTCFG);
            u[2] |= mask(STRTAB_STE_2_S2VMID)
                | mask(STRTAB_STE_2_VTCR)
                | mask(STRTAB_STE_2_S2AA64)
                | mask(STRTAB_STE_2_S2ENDI)
                | mask(STRTAB_STE_2_S2PTW)
                | mask(STRTAB_STE_2_S2S)
                | mask(STRTAB_STE_2_S2R);
            u[3] |= STRTAB_STE_3_S2TTB_MASK;
        }
        if cfg == STRTAB_STE_0_CFG_BYPASS {
            u[1] |= mask(STRTAB_STE_1_SHCFG);
        }
        u
    }

    /// `arm_smmu_get_ste_update_safe()`: bits that may change in any
    /// order while both entries use them (`EATS` between abort and trans
    /// when neither entry uses `S1CHK` or `S2S`; `MEV` always).
    #[must_use]
    pub const fn update_safe(cur: &Self, target: &Self) -> [u64; ENTRY_QWORDS] {
        let mut s = [0u64; ENTRY_QWORDS];
        let eats_s1chk = prep(STRTAB_STE_1_EATS, STRTAB_STE_1_EATS_S1CHK);
        let eats_trans = prep(STRTAB_STE_1_EATS, STRTAB_STE_1_EATS_TRANS);
        if (cur.0[1] | target.0[1]) & eats_s1chk == 0
            && (cur.0[2] | target.0[2]) & mask(STRTAB_STE_2_S2S) == 0
        {
            s[1] |= eats_trans;
        }
        s[1] |= mask(STRTAB_STE_1_MEV);
        s
    }

    /// The 64 bytes the table holds.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; STE_SIZE] {
        super::qwords_to_bytes(&self.0)
    }

    /// An entry read back from the table.
    #[must_use]
    pub fn from_bytes(b: &[u8; STE_SIZE]) -> Self {
        Self(super::qwords_from_bytes(b))
    }
}

/// `arm_smmu_write_strtab_l1_desc()`: a level-1 descriptor pointing at a
/// level-2 table of `2^STRTAB_SPLIT` STEs (`Span = STRTAB_SPLIT + 1`).
#[inline]
#[must_use]
pub const fn l1_desc(l2ptr: u64) -> u64 {
    prep(STRTAB_L1_DESC_SPAN, STRTAB_SPLIT as u64 + 1) | (l2ptr & STRTAB_L1_DESC_L2PTR_MASK)
}

/// A level-1 descriptor's `(span, l2ptr)`; span 0 is invalid.
#[inline]
#[must_use]
pub const fn l1_desc_decode(d: u64) -> (u8, u64) {
    (
        get(STRTAB_L1_DESC_SPAN, d) as u8,
        d & STRTAB_L1_DESC_L2PTR_MASK,
    )
}

/// `arm_smmu_strtab_l1_idx()`.
#[inline(always)]
#[must_use]
pub const fn l1_idx(sid: u32) -> u32 {
    sid / STRTAB_NUM_L2_STES
}

/// `arm_smmu_strtab_l2_idx()`.
#[inline(always)]
#[must_use]
pub const fn l2_idx(sid: u32) -> u32 {
    sid % STRTAB_NUM_L2_STES
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_kunit_layouts() {
        // arm-smmu-v3-test.c builds these the same way.
        assert_eq!(Ste::abort().0[0], 1);
        assert_eq!(Ste::bypass(&StreamOpts::default()).0[0], 1 | (4 << 1));
        let o = StreamOpts {
            attr_types_ovr: true,
            ..StreamOpts::default()
        };
        assert_eq!(Ste::bypass(&o).0[1], 1 << 44);
        let s1 = Ste::cdtable(
            CdTablePtr {
                addr: 0x1234_5000,
                s1fmt: 0,
                s1cdmax: 0,
            },
            S1Dss::Ssid0,
            false,
            &StreamOpts::default(),
        );
        assert_eq!(s1.0[0], 1 | (5 << 1) | 0x1234_5000);
        assert_eq!(s1.0[1], 2 | (1 << 2) | (1 << 4) | (3 << 6));
        assert_eq!(s1.config(), STRTAB_STE_0_CFG_S1_TRANS);
        assert_eq!(s1.s1_context_ptr(), 0x1234_5000);
        assert_eq!(l1_desc(0x8000_0000), 0x8000_0000 | 9);
        assert_eq!(l1_desc_decode(l1_desc(0x8000_0000)), (9, 0x8000_0000));
        assert_eq!((l1_idx(0x1_0203), l2_idx(0x1_0203)), (0x102, 3));
    }

    fn opts() -> impl Strategy<Value = StreamOpts> {
        (any::<bool>(), any::<bool>(), any::<bool>(), any::<bool>()).prop_map(|(a, b, c, d)| {
            StreamOpts {
                attr_types_ovr: a,
                s1stalld: b,
                instcfg_data: c,
                e2h: d,
            }
        })
    }

    proptest! {
        /// Linux's kunit check: a make function never sets a bit its
        /// `used` mask does not name (`WARN_ON_ONCE(target[i] & ~target_used[i])`).
        #[test]
        fn made_entries_only_set_used_bits(o in opts(), addr in any::<u64>(), fmt in 0u8..4, cdmax in 0u8..32,
                                           dss in 0u8..3, ats in any::<bool>(), vmid in any::<u16>(),
                                           vtcr in any::<u64>(), vttbr in any::<u64>()) {
            let dss = [S1Dss::Terminate, S1Dss::Bypass, S1Dss::Ssid0][dss as usize];
            let s2 = S2Cfg { vmid, vtcr, vttbr, fwb: ats, stall: !ats };
            for ste in [
                Ste::abort(),
                Ste::bypass(&o),
                Ste::cdtable(CdTablePtr { addr, s1fmt: fmt, s1cdmax: cdmax }, dss, ats, &o),
                Ste::s2(s2, ats, &o),
            ] {
                let used = ste.used();
                for i in 0..ENTRY_QWORDS {
                    prop_assert_eq!(ste.0[i] & !used[i], 0, "qword {} of {:x?}", i, ste);
                }
                prop_assert_eq!(Ste::from_bytes(&ste.to_bytes()), ste);
            }
        }
    }
}
