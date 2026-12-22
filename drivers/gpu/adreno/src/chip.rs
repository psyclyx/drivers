//! What differs between chips, as rows of one table.
//!
//! Every value is the vendor's for this chip unless its comment says
//! otherwise. The README lists each difference from upstream.
use crate::regs::{self, CpProtect, RbbmInt0, number};
use crate::{Error, Result, Unsupported};
use hw::Reg;

/// `CHIPID`: core, major, minor, patch, one byte each.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChipId(pub u32);

/// How the GMU's job is done. The chip id does not tell: "holi" and the
/// plain Adreno 619 share theirs, so the platform has to say.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    /// No GMU. The host writes the few GMU registers that exist.
    Wrapper,
    /// A GMU with firmware of its own.
    Gmu,
}

/// Things an embedder may want that this version does not do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Feature {
    /// Switching rings in the middle of a submission.
    Preemption,
    /// Stopping clocks with the state kept.
    Nap,
    /// Secure contexts and buffers.
    ProtectedContent,
    /// Performance counters for user space.
    PerfCounters,
    /// Mappings that snoop the CPU caches. The chip cannot.
    IoCoherency,
}

/// Ask before advertising a feature to user space. None is there yet.
pub const fn require(feature: Feature) -> Result<()> {
    Err(Error::Unsupported(Unsupported::Feature(feature)))
}

/// One register write: a byte offset in the core window and a value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    /// Byte offset.
    pub offset: usize,
    /// Value.
    pub value: u32,
}

const fn w<T>(reg: Reg<T>, value: u32) -> Write {
    Write {
        offset: reg.offset,
        value,
    }
}

/// Registers that user commands may not write, or not even read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Span {
    /// First register number.
    pub first: u32,
    /// Last register number.
    pub last: u32,
    /// Refuse reads as well.
    pub secret: bool,
}

impl Span {
    /// The most registers a span can cover.
    pub const MAX: u32 = 0x2000;

    /// The `CP_PROTECT_REG` value (`A6XX_PROTECT_NORDWR`,
    /// `A6XX_PROTECT_RDONLY`). `None` for a span the fields cannot hold.
    #[must_use]
    pub const fn encode(self) -> Option<CpProtect> {
        if self.first > self.last || self.last > 0x3_ffff || self.last - self.first >= Self::MAX {
            return None;
        }
        Some(CpProtect(
            self.first | (self.last - self.first) << 18 | (self.secret as u32) << 31,
        ))
    }
}

/// Written, may be read.
const fn rdonly(first: u32, last: u32) -> Span {
    Span {
        first,
        last,
        secret: false,
    }
}
const fn nordwr(first: u32, last: u32) -> Span {
    Span {
        first,
        last,
        secret: true,
    }
}

/// An operating point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Level {
    /// Core clock.
    pub hz: u32,
    /// `RPMH_REGULATOR_LEVEL_*` the `vdd_gx` rail needs first.
    pub corner: u16,
    /// Memory bandwidth to vote for before the clock changes, in kB/s:
    /// usual, least, most.
    pub bandwidth: [u32; 3],
}

/// What a speed-bin fuse permits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bin {
    /// Fuse value.
    pub fuse: u8,
    /// Index of the fastest permitted level.
    pub fastest: u8,
}

/// A chip.
#[derive(Debug)]
pub struct Chip {
    /// Identity.
    pub id: ChipId,
    /// Who does the GMU's job.
    pub variant: Variant,
    /// Where the on-chip memory appears in every address space.
    pub gmem_base: u64,
    /// Its size.
    pub gmem_len: u32,
    /// Virtual address bits.
    pub va_bits: u8,
    /// Physical address bits.
    pub pa_bits: u8,
    /// ASIDs that belong to the SMMU's banks, first and last. Bank 0 is the
    /// GPU's own, so its ASID is free for a space.
    pub bank_asids: (u16, u16),
    /// Registers written once per power-up, in order.
    pub statics: &'static [Write],
    /// Clock gating, written with the SP clock off.
    pub gating: &'static [Write],
    /// `RBBM_CLOCK_CNTL` that starts the gating.
    pub gating_on: u32,
    /// The protection table, one span per register. The last one reaches to
    /// the end of the register space.
    pub protect: &'static [Span; 32],
    /// Interrupts taken.
    pub interrupts: RbbmInt0,
    /// Operating points, fastest first.
    pub levels: &'static [Level],
    /// Speed bins.
    pub bins: &'static [Bin],
}

impl Chip {
    /// The row for a chip, if there is one.
    #[must_use]
    pub fn find(id: ChipId, variant: Variant) -> Option<&'static Self> {
        CHIPS.iter().find(|c| c.id == id && c.variant == variant)
    }

    /// The operating points a part may use. A fuse value that is not in the
    /// table is refused: treating it as 0 would overclock a slow part
    /// (`adreno_get_speed_bin()` on the vendor side also stops here).
    pub fn levels(&self, fuse: u8) -> Result<&'static [Level]> {
        match self.bins.iter().find(|b| b.fuse == fuse) {
            Some(bin) => Ok(&self.levels[usize::from(bin.fastest)..]),
            None => Err(Unsupported::SpeedBin(fuse.into()).into()),
        }
    }
}

const CHIPS: &[Chip] = &[A619_HOLI];

const GMEM_BASE: u64 = 0x10_0000;
const GMEM_LEN: u32 = 0x8_0000;
/// Bank bits of the display's compressed framebuffers, less 13.
const HIGHEST_BANK_LOW: u32 = 1;

/// `adreno_gpu_core_a619_variant`, `a6xx_start()`.
#[allow(clippy::wildcard_imports)] // the tables name most of the map
const A619_HOLI: Chip = Chip {
    id: ChipId(0x0601_0900),
    variant: Variant::Wrapper,
    gmem_base: GMEM_BASE,
    gmem_len: GMEM_LEN,
    va_bits: 39,
    pa_bits: 36,
    bank_asids: (2, 8),
    statics: &{
        use regs::*;
        const LAST_WRITE: u64 = 0x0001_ffff_ffff_ffc0;
        const NOWHERE: u64 = 0x0001_ffff_ffff_f000;
        const GMEM_END: u32 = GMEM_BASE as u32 + GMEM_LEN - 1;
        [
            // No protected content: an empty range.
            w(RBBM_SECVID_TSB_CNTL, 0),
            w(RBBM_SECVID_TSB_TRUSTED_BASE_LO, 0),
            w(RBBM_SECVID_TSB_TRUSTED_BASE_HI, 0),
            w(RBBM_SECVID_TSB_TRUSTED_SIZE, 0),
            // 64-bit addresses everywhere.
            w(CP_ADDR_MODE_CNTL, 1),
            w(VSC_ADDR_MODE_CNTL, 1),
            w(GRAS_ADDR_MODE_CNTL, 1),
            w(RB_ADDR_MODE_CNTL, 1),
            w(PC_ADDR_MODE_CNTL, 1),
            w(HLSQ_ADDR_MODE_CNTL, 1),
            w(VFD_ADDR_MODE_CNTL, 1),
            w(VPC_ADDR_MODE_CNTL, 1),
            w(UCHE_ADDR_MODE_CNTL, 1),
            w(SP_ADDR_MODE_CNTL, 1),
            w(TPL1_ADDR_MODE_CNTL, 1),
            w(RBBM_SECVID_TSB_ADDR_MODE_CNTL, 1),
            w(RBBM_VBIF_CLIENT_QOS_CNTL, 3),
            // Every block counts as busy for the busy counter.
            w(RBBM_PERFCTR_GPU_BUSY_MASKED, u32::MAX),
            // No write-through window and no trap window.
            w(UCHE_WRITE_RANGE_MAX_LO, LAST_WRITE as u32),
            w(UCHE_WRITE_RANGE_MAX_HI, (LAST_WRITE >> 32) as u32),
            w(UCHE_TRAP_BASE_LO, NOWHERE as u32),
            w(UCHE_TRAP_BASE_HI, (NOWHERE >> 32) as u32),
            w(UCHE_WRITE_THRU_BASE_LO, NOWHERE as u32),
            w(UCHE_WRITE_THRU_BASE_HI, (NOWHERE >> 32) as u32),
            w(UCHE_GMEM_RANGE_MIN_LO, GMEM_BASE as u32),
            w(UCHE_GMEM_RANGE_MIN_HI, 0),
            w(UCHE_GMEM_RANGE_MAX_LO, GMEM_END),
            w(UCHE_GMEM_RANGE_MAX_HI, 0),
            w(UCHE_FILTER_CNTL, 0x804),
            w(UCHE_CACHE_WAYS, 4),
            w(CP_ROQ_THRESHOLDS_2, 0x0100_00c0),
            w(CP_ROQ_THRESHOLDS_1, 0x8040_362c),
            w(CP_MEM_POOL_SIZE, 128),
            w(PC_DBG_ECO_CNTL, 0x1_8000),
            w(CP_AHB_CNTL, 1),
            w(RBBM_PERFCTR_CNTL, 1),
            // UBWC 2.0, highest bank bit 14. The display must agree.
            w(
                RB_NC_MODE_CNTL,
                RbNcModeCntl(0)
                    .with(RbNcModeCntl::LOWER_BIT, HIGHEST_BANK_LOW)
                    .0,
            ),
            w(
                TPL1_NC_MODE_CNTL,
                Tpl1NcModeCntl(0)
                    .with(Tpl1NcModeCntl::LOWER_BIT, HIGHEST_BANK_LOW)
                    .0,
            ),
            w(SP_NC_MODE_CNTL, HIGHEST_BANK_LOW << 1),
            w(UCHE_MODE_CNTL, HIGHEST_BANK_LOW << 21),
            w(
                RBBM_INTERFACE_HANG_INT_CNTL,
                HangIntCntl(0x3f_ffff).with(HangIntCntl::ENABLE, 1).0,
            ),
            // Record which unit a page fault came from.
            w(UCHE_CLIENT_PF, 1),
        ]
    },
    gating: &{
        use regs::*;
        // `a615_hwcg_regs`
        [
            w(RBBM_CLOCK_CNTL_SP0, 0x0222_2222),
            w(RBBM_CLOCK_CNTL2_SP0, 0x0222_2220),
            w(RBBM_CLOCK_DELAY_SP0, 0x0000_0080),
            w(RBBM_CLOCK_HYST_SP0, 0x0000_f3cf),
            w(RBBM_CLOCK_CNTL_TP0, 0x0222_2222),
            w(RBBM_CLOCK_CNTL_TP1, 0x0222_2222),
            w(RBBM_CLOCK_CNTL2_TP0, 0x2222_2222),
            w(RBBM_CLOCK_CNTL2_TP1, 0x2222_2222),
            w(RBBM_CLOCK_CNTL3_TP0, 0x2222_2222),
            w(RBBM_CLOCK_CNTL3_TP1, 0x2222_2222),
            w(RBBM_CLOCK_CNTL4_TP0, 0x0002_2222),
            w(RBBM_CLOCK_CNTL4_TP1, 0x0002_2222),
            w(RBBM_CLOCK_HYST_TP0, 0x7777_7777),
            w(RBBM_CLOCK_HYST_TP1, 0x7777_7777),
            w(RBBM_CLOCK_HYST2_TP0, 0x7777_7777),
            w(RBBM_CLOCK_HYST2_TP1, 0x7777_7777),
            w(RBBM_CLOCK_HYST3_TP0, 0x7777_7777),
            w(RBBM_CLOCK_HYST3_TP1, 0x7777_7777),
            w(RBBM_CLOCK_HYST4_TP0, 0x0007_7777),
            w(RBBM_CLOCK_HYST4_TP1, 0x0007_7777),
            w(RBBM_CLOCK_DELAY_TP0, 0x1111_1111),
            w(RBBM_CLOCK_DELAY_TP1, 0x1111_1111),
            w(RBBM_CLOCK_DELAY2_TP0, 0x1111_1111),
            w(RBBM_CLOCK_DELAY2_TP1, 0x1111_1111),
            w(RBBM_CLOCK_DELAY3_TP0, 0x1111_1111),
            w(RBBM_CLOCK_DELAY3_TP1, 0x1111_1111),
            w(RBBM_CLOCK_DELAY4_TP0, 0x0001_1111),
            w(RBBM_CLOCK_DELAY4_TP1, 0x0001_1111),
            w(RBBM_CLOCK_CNTL_UCHE, 0x2222_2222),
            w(RBBM_CLOCK_CNTL2_UCHE, 0x2222_2222),
            w(RBBM_CLOCK_CNTL3_UCHE, 0x2222_2222),
            w(RBBM_CLOCK_CNTL4_UCHE, 0x0022_2222),
            w(RBBM_CLOCK_HYST_UCHE, 0x0000_0004),
            w(RBBM_CLOCK_DELAY_UCHE, 0x0000_0002),
            w(RBBM_CLOCK_CNTL_RB0, 0x2222_2222),
            w(RBBM_CLOCK_CNTL2_RB0, 0x0000_2222),
            w(RBBM_CLOCK_CNTL_CCU0, 0x0000_2220),
            w(RBBM_CLOCK_CNTL_CCU1, 0x0000_2220),
            w(RBBM_CLOCK_CNTL_CCU2, 0x0000_2220),
            w(RBBM_CLOCK_CNTL_CCU3, 0x0000_2220),
            w(RBBM_CLOCK_HYST_RB_CCU0, 0x0004_0f00),
            w(RBBM_CLOCK_HYST_RB_CCU1, 0x0004_0f00),
            w(RBBM_CLOCK_HYST_RB_CCU2, 0x0004_0f00),
            w(RBBM_CLOCK_HYST_RB_CCU3, 0x0004_0f00),
            w(RBBM_CLOCK_CNTL_RAC, 0x0502_2022),
            w(RBBM_CLOCK_CNTL2_RAC, 0x0000_5555),
            w(RBBM_CLOCK_DELAY_RAC, 0x0000_0011),
            w(RBBM_CLOCK_HYST_RAC, 0x0044_5044),
            w(RBBM_CLOCK_CNTL_TSE_RAS_RBBM, 0x0422_2222),
            w(RBBM_CLOCK_MODE_GPC, 0x0022_2222),
            w(RBBM_CLOCK_MODE_VFD, 0x0000_2222),
            w(RBBM_CLOCK_HYST_TSE_RAS_RBBM, 0x0000_0000),
            w(RBBM_CLOCK_HYST_GPC, 0x0410_4004),
            w(RBBM_CLOCK_HYST_VFD, 0x0000_0000),
            w(RBBM_CLOCK_DELAY_HLSQ, 0x0000_0000),
            w(RBBM_CLOCK_DELAY_TSE_RAS_RBBM, 0x0000_4000),
            w(RBBM_CLOCK_DELAY_GPC, 0x0000_0200),
            w(RBBM_CLOCK_DELAY_VFD, 0x0000_2222),
            w(RBBM_CLOCK_DELAY_HLSQ_2, 0x0000_0002),
            w(RBBM_CLOCK_MODE_HLSQ, 0x0000_2222),
            w(RBBM_CLOCK_CNTL_GMU_GX, 0x0000_0222),
            w(RBBM_CLOCK_DELAY_GMU_GX, 0x0000_0111),
            w(RBBM_CLOCK_HYST_GMU_GX, 0x0000_0555),
        ]
    },
    gating_on: 0x8aa8_aa82,
    // `a630_protected_regs`
    protect: &[
        rdonly(0x00000, 0x004ff),
        rdonly(0x00501, 0x00506),
        rdonly(0x0050b, 0x007ff),
        nordwr(0x0050e, 0x0050e),
        nordwr(0x00510, 0x00510),
        nordwr(0x00534, 0x00534),
        nordwr(0x00800, 0x00882),
        nordwr(0x008a0, 0x008a8),
        nordwr(0x008ab, 0x008cf),
        // Upstream starts at 0x8de so that user space can select counters.
        rdonly(0x008d0, 0x0098c),
        nordwr(0x00900, 0x0094d),
        nordwr(0x0098d, 0x00bff),
        nordwr(0x00e00, 0x00e01),
        nordwr(0x00e03, 0x00e0f),
        nordwr(0x03c00, 0x03cc3),
        rdonly(0x03cc4, 0x05cc3),
        nordwr(0x08630, 0x087ff),
        nordwr(0x08e00, 0x08e00),
        nordwr(0x08e08, 0x08e08),
        nordwr(0x08e50, 0x08e6f),
        nordwr(0x09624, 0x097ff),
        nordwr(0x09e70, 0x09e71),
        nordwr(0x09e78, 0x09fff),
        nordwr(0x0a630, 0x0a7ff),
        nordwr(0x0ae02, 0x0ae02),
        nordwr(0x0ae50, 0x0b17f),
        nordwr(0x0b604, 0x0b604),
        nordwr(0x0be02, 0x0be03),
        nordwr(0x0be20, 0x0d5ff),
        nordwr(0x0f000, 0x0fbff),
        rdonly(0x0fc00, 0x11bff),
        nordwr(0x11c00, 0x11c00),
    ],
    // `A6XX_INT_MASK` without `CP_SW`, which only preemption raises.
    interrupts: RbbmInt0(0)
        .with(RbbmInt0::CP_AHB_ERROR, 1)
        .with(RbbmInt0::RBBM_ATB_ASYNCFIFO_OVERFLOW, 1)
        .with(RbbmInt0::RBBM_GPC_ERROR, 1)
        .with(RbbmInt0::CP_HW_ERROR, 1)
        .with(RbbmInt0::CP_IB2, 1)
        .with(RbbmInt0::CP_IB1, 1)
        .with(RbbmInt0::CP_RB, 1)
        .with(RbbmInt0::CP_CACHE_FLUSH_TS, 1)
        .with(RbbmInt0::RBBM_ATB_BUS_OVERFLOW, 1)
        .with(RbbmInt0::RBBM_HANG_DETECT, 1)
        .with(RbbmInt0::UCHE_OOB_ACCESS, 1)
        .with(RbbmInt0::UCHE_TRAP_INTR, 1)
        .with(RbbmInt0::TSBWRITEERROR, 1),
    levels: &{
        // The device tree's DDR votes in kB/s.
        const DDR: [u32; 10] = [
            0, 0x1a_e1b6, 0x20_9a8e, 0x28_973c, 0x2d_c6c0, 0x3c_9e30, 0x50_a524, 0x5c_af6a,
            0x6b_86db, 0x7c_b163,
        ];
        const fn level(mhz: u32, corner: u16, usual: usize, least: usize, most: usize) -> Level {
            Level {
                hz: mhz * 1_000_000,
                corner,
                bandwidth: [DDR[usual], DDR[least], DDR[most]],
            }
        }
        [
            level(875, 0x1a0, 9, 8, 9),
            level(800, 0x180, 8, 7, 9),
            level(650, 0x140, 7, 5, 9),
            level(565, 0x100, 6, 5, 8),
            level(430, 0x0c0, 5, 4, 7),
            level(355, 0x080, 4, 2, 5),
            level(253, 0x040, 2, 1, 4),
        ]
    },
    bins: &[
        Bin {
            fuse: 0,
            fastest: 0,
        },
        Bin {
            fuse: 138,
            fastest: 2,
        },
        Bin {
            fuse: 92,
            fastest: 4,
        },
    ],
};

// The table must encode, and its last span must be the open-ended one.
const _: () = {
    let mut i = 0;
    while i < A619_HOLI.protect.len() {
        assert!(A619_HOLI.protect[i].encode().is_some());
        i += 1;
    }
    assert!(number(regs::RBBM_SECVID_TRUST_CNTL) == 0xf400);
};

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn protection_table_matches_the_vendor_macros() {
        // Computed by the vendor's `A6XX_PROTECT_*` macros.
        const WANT: [u32; 32] = [
            0x13fc_0000,
            0x0014_0501,
            0x0bd0_050b,
            0x8000_050e,
            0x8000_0510,
            0x8000_0534,
            0x8208_0800,
            0x8020_08a0,
            0x8090_08ab,
            0x02f0_08d0,
            0x8134_0900,
            0x89c8_098d,
            0x8004_0e00,
            0x8030_0e03,
            0x830c_3c00,
            0x7ffc_3cc4,
            0x873c_8630,
            0x8000_8e00,
            0x8000_8e08,
            0x807c_8e50,
            0x876c_9624,
            0x8004_9e70,
            0x861c_9e78,
            0x873c_a630,
            0x8000_ae02,
            0x8cbc_ae50,
            0x8000_b604,
            0x8004_be02,
            0xdf7c_be20,
            0xaffc_f000,
            0x7ffc_fc00,
            0x8001_1c00,
        ];
        for (span, want) in A619_HOLI.protect.iter().zip(WANT) {
            assert_eq!(span.encode().unwrap().0, want, "{span:x?}");
        }
        assert_eq!(A619_HOLI.interrupts.0, 0x13d0_e2c2);
        assert_eq!(A619_HOLI.gating.len(), 63);
    }

    #[test]
    fn only_this_chip() {
        assert!(Chip::find(ChipId(0x0601_0900), Variant::Wrapper).is_some());
        assert!(Chip::find(ChipId(0x0601_0900), Variant::Gmu).is_none());
        assert!(Chip::find(ChipId(0x0601_0901), Variant::Wrapper).is_none());
    }

    #[test]
    fn an_unknown_bin_is_refused() {
        let top = |fuse| A619_HOLI.levels(fuse).map(|l| l[0].hz / 1_000_000);
        assert_eq!((top(0), top(138), top(92)), (Ok(875), Ok(650), Ok(430)));
        for fuse in (0..=255).filter(|f| ![0, 92, 138].contains(f)) {
            assert_eq!(top(fuse), Err(Unsupported::SpeedBin(fuse.into()).into()));
        }
    }

    proptest! {
        #[test]
        fn spans_round_trip(first in 0u32..0x4_0000, len in 0u32..0x3000, secret: bool) {
            let span = Span { first, last: first + len, secret };
            match span.encode() {
                Some(p) => {
                    prop_assert_eq!(p.get(CpProtect::BASE_ADDR), first);
                    prop_assert_eq!(p.get(CpProtect::MASK_LEN), len);
                    prop_assert_eq!(p.is_set(CpProtect::READ), secret);
                }
                None => prop_assert!(len >= Span::MAX || first + len > 0x3_ffff),
            }
        }
    }
}
