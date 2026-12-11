//! ARM LPAE stage-1 translation table entries with a 4 KiB granule, and
//! the level arithmetic of `io-pgtable-arm.c` (`ARM_LPAE_LVL_SHIFT`,
//! `ARM_LPAE_LVL_IDX`, `ARM_LPAE_BLOCK_SIZE`, `paddr_to_iopte()`,
//! `iopte_to_paddr()`, `arm_lpae_prot_to_pte()`, `iopte_leaf()`,
//! `iopte_table()`; Arm ARM D8 "The AArch64 Virtual Memory System
//! Architecture").

use core::fmt;

/// `ARM_LPAE_MAX_LEVELS`.
pub const ARM_LPAE_MAX_LEVELS: u8 = 4;
/// The granule: 4 KiB.
pub const GRANULE_SHIFT: u8 = 12;
/// `ARM_LPAE_GRANULE` for 4 KiB.
pub const GRANULE: u64 = 1 << GRANULE_SHIFT;
/// `bits_per_level` for a 4 KiB granule.
pub const BITS_PER_LEVEL: u8 = 9;
/// `ARM_LPAE_PTES_PER_TABLE`.
pub const PTES_PER_TABLE: usize = 512;
/// The smallest input address size this module builds tables for.
pub const MIN_IAS: u8 = 25;
/// The largest input and output address size with a 4 KiB granule and no
/// `DS` (52-bit) support.
pub const MAX_ADDR_BITS: u8 = 48;

/// `ARM_LPAE_PTE_TYPE_MASK`.
pub const ARM_LPAE_PTE_TYPE_MASK: u64 = 0x3;
/// `ARM_LPAE_PTE_TYPE_BLOCK`.
pub const ARM_LPAE_PTE_TYPE_BLOCK: u64 = 1;
/// `ARM_LPAE_PTE_TYPE_TABLE`.
pub const ARM_LPAE_PTE_TYPE_TABLE: u64 = 3;
/// `ARM_LPAE_PTE_TYPE_PAGE`.
pub const ARM_LPAE_PTE_TYPE_PAGE: u64 = 3;
/// `ARM_LPAE_PTE_ADDR_MASK` (bits 47:12).
pub const ARM_LPAE_PTE_ADDR_MASK: u64 = 0x0000_ffff_ffff_f000;
/// `ARM_LPAE_PTE_NSTABLE`.
pub const ARM_LPAE_PTE_NSTABLE: u64 = 1 << 63;
/// `ARM_LPAE_PTE_XN` (`UXN | PXN`).
pub const ARM_LPAE_PTE_XN: u64 = 3 << 53;
/// `ARM_LPAE_PTE_DBM`.
pub const ARM_LPAE_PTE_DBM: u64 = 1 << 51;
/// `ARM_LPAE_PTE_AF`.
pub const ARM_LPAE_PTE_AF: u64 = 1 << 10;
/// `ARM_LPAE_PTE_SH_OS`.
pub const ARM_LPAE_PTE_SH_OS: u64 = 2 << 8;
/// `ARM_LPAE_PTE_SH_IS`.
pub const ARM_LPAE_PTE_SH_IS: u64 = 3 << 8;
/// `ARM_LPAE_PTE_NS`.
pub const ARM_LPAE_PTE_NS: u64 = 1 << 5;
/// `ARM_LPAE_PTE_VALID`.
pub const ARM_LPAE_PTE_VALID: u64 = 1;
/// `ARM_LPAE_PTE_AP_UNPRIV`.
pub const ARM_LPAE_PTE_AP_UNPRIV: u64 = 1 << 6;
/// `ARM_LPAE_PTE_AP_RDONLY`.
pub const ARM_LPAE_PTE_AP_RDONLY: u64 = 1 << 7;
/// `ARM_LPAE_PTE_ATTRINDX_SHIFT`.
pub const ARM_LPAE_PTE_ATTRINDX_SHIFT: u32 = 2;
/// `ARM_LPAE_PTE_nG`.
pub const ARM_LPAE_PTE_NG: u64 = 1 << 11;

hw::flags! {
    /// What a mapping allows (`IOMMU_READ`, `IOMMU_WRITE`, ... of
    /// `include/linux/iommu.h`).
    pub struct Perms(u32) {
        /// The device may read.
        READ = 0, "IOMMU_READ";
        /// The device may write.
        WRITE = 1, "IOMMU_WRITE";
        /// Cache-coherent memory (normal write-back, inner shareable).
        CACHE = 2, "IOMMU_CACHE";
        /// No instruction fetches.
        NOEXEC = 3, "IOMMU_NOEXEC";
        /// Device memory (`Device-nGnRE`).
        MMIO = 4, "IOMMU_MMIO";
        /// Privileged accesses only.
        PRIV = 5, "IOMMU_PRIV";
    }
}

/// `ARM_LPAE_LVL_SHIFT(l)`: the input address bit a level's index starts at.
#[inline(always)]
#[must_use]
pub const fn lvl_shift(level: u8) -> u32 {
    (ARM_LPAE_MAX_LEVELS - level) as u32 * BITS_PER_LEVEL as u32 + 3
}

/// `ARM_LPAE_BLOCK_SIZE(l)`: bytes one entry at `level` maps (512 GiB,
/// 1 GiB, 2 MiB, 4 KiB for levels 0..3).
#[inline(always)]
#[must_use]
pub const fn block_size(level: u8) -> u64 {
    1 << lvl_shift(level)
}

/// The shape of a table for one input address size
/// (`arm_lpae_alloc_pgtable()`: `start_level`, `pgd_bits`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    ias: u8,
    start_level: u8,
    pgd_bits: u8,
}

impl Geometry {
    /// The geometry for `ias` input address bits (`MIN_IAS..=48`).
    #[must_use]
    pub const fn new(ias: u8) -> Option<Self> {
        if ias < MIN_IAS || ias > MAX_ADDR_BITS {
            return None;
        }
        let va_bits = ias - GRANULE_SHIFT;
        let levels = va_bits.div_ceil(BITS_PER_LEVEL);
        Some(Self {
            ias,
            start_level: ARM_LPAE_MAX_LEVELS - levels,
            pgd_bits: va_bits - BITS_PER_LEVEL * (levels - 1),
        })
    }

    /// Input address bits.
    #[inline(always)]
    #[must_use]
    pub const fn ias(self) -> u8 {
        self.ias
    }

    /// The level of the root table.
    #[inline(always)]
    #[must_use]
    pub const fn start_level(self) -> u8 {
        self.start_level
    }

    /// Index bits of the root table (at most 9: it fits one page).
    #[inline(always)]
    #[must_use]
    pub const fn pgd_bits(self) -> u8 {
        self.pgd_bits
    }

    /// `ARM_LPAE_LVL_IDX(iova, l)`: the entry of the table at `level` that
    /// maps `iova`.
    #[inline(always)]
    #[must_use]
    pub const fn lvl_idx(self, iova: u64, level: u8) -> usize {
        let bits = if level == self.start_level {
            self.pgd_bits
        } else {
            BITS_PER_LEVEL
        };
        ((iova >> lvl_shift(level)) & ((1 << bits) - 1)) as usize
    }

    /// Does `iova` fit the input range (`iova >> ias == 0`)?
    #[inline(always)]
    #[must_use]
    pub const fn covers(self, iova: u64) -> bool {
        iova >> self.ias == 0
    }

    /// `arm_lpae_max_entries()`: entries of the table at `level` from the
    /// one mapping `iova` to its end.
    #[inline(always)]
    #[must_use]
    pub const fn max_entries(self, iova: u64, level: u8) -> usize {
        let per = if level == self.start_level {
            1 << self.pgd_bits
        } else {
            PTES_PER_TABLE
        };
        per - self.lvl_idx(iova, level)
    }
}

/// One translation table entry.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Pte(pub u64);

impl Pte {
    /// An invalid (zero) entry.
    pub const EMPTY: Self = Self(0);

    /// `arm_lpae_install_table()`'s new entry: a table descriptor for the
    /// next-level table at `table`.
    #[inline(always)]
    #[must_use]
    pub const fn table(table: u64) -> Self {
        Self((table & ARM_LPAE_PTE_ADDR_MASK) | ARM_LPAE_PTE_TYPE_TABLE)
    }

    /// `__arm_lpae_init_pte()`: a leaf at `level` mapping `pa` with the
    /// attribute bits `prot` (from [`prot_to_pte`]): a page descriptor at
    /// level 3, a block descriptor above.
    #[inline(always)]
    #[must_use]
    pub const fn leaf(pa: u64, prot: u64, level: u8) -> Self {
        let ty = if level == ARM_LPAE_MAX_LEVELS - 1 {
            ARM_LPAE_PTE_TYPE_PAGE
        } else {
            ARM_LPAE_PTE_TYPE_BLOCK
        };
        Self(prot | ty | (pa & ARM_LPAE_PTE_ADDR_MASK))
    }

    /// Is the entry zero (`!pte`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// `iopte_type()`.
    #[inline(always)]
    #[must_use]
    pub const fn ty(self) -> u64 {
        self.0 & ARM_LPAE_PTE_TYPE_MASK
    }

    /// `iopte_leaf(pte, lvl)`.
    #[inline(always)]
    #[must_use]
    pub const fn is_leaf(self, level: u8) -> bool {
        if level == ARM_LPAE_MAX_LEVELS - 1 {
            self.ty() == ARM_LPAE_PTE_TYPE_PAGE
        } else {
            self.ty() == ARM_LPAE_PTE_TYPE_BLOCK
        }
    }

    /// `iopte_table(pte, lvl)`.
    #[inline(always)]
    #[must_use]
    pub const fn is_table(self, level: u8) -> bool {
        level != ARM_LPAE_MAX_LEVELS - 1 && self.ty() == ARM_LPAE_PTE_TYPE_TABLE
    }

    /// `iopte_to_paddr()`: the output (or next-table) address.
    #[inline(always)]
    #[must_use]
    pub const fn addr(self) -> u64 {
        self.0 & ARM_LPAE_PTE_ADDR_MASK
    }

    /// The attribute bits of a leaf (everything but type and address).
    #[inline(always)]
    #[must_use]
    pub const fn attrs(self) -> u64 {
        self.0 & !(ARM_LPAE_PTE_ADDR_MASK | ARM_LPAE_PTE_TYPE_MASK)
    }

    /// May the device read through this leaf?
    #[inline(always)]
    #[must_use]
    pub const fn readable(self) -> bool {
        self.0 & ARM_LPAE_PTE_VALID != 0
    }

    /// May the device write through this leaf (not `AP[2]` read-only)?
    #[inline(always)]
    #[must_use]
    pub const fn writable(self) -> bool {
        self.readable() && self.0 & ARM_LPAE_PTE_AP_RDONLY == 0
    }
}

impl fmt::Debug for Pte {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Pte({:#x})", self.0)
    }
}

/// `arm_lpae_prot_to_pte()` for stage 1: not-global; read-only unless
/// writable; unprivileged unless `PRIV`; the MAIR index for `MMIO` or
/// `CACHE`; inner-shareable when cacheable, outer otherwise; `XN` for
/// `NOEXEC`; the access flag always set.
#[inline]
#[must_use]
pub const fn prot_to_pte(p: Perms) -> u64 {
    let mut pte = ARM_LPAE_PTE_NG;
    if !p.contains(Perms::WRITE) && p.contains(Perms::READ) {
        pte |= ARM_LPAE_PTE_AP_RDONLY;
    }
    if !p.contains(Perms::PRIV) {
        pte |= ARM_LPAE_PTE_AP_UNPRIV;
    }
    if p.contains(Perms::MMIO) {
        pte |= (super::cd::ARM_LPAE_MAIR_ATTR_IDX_DEV as u64) << ARM_LPAE_PTE_ATTRINDX_SHIFT;
    } else if p.contains(Perms::CACHE) {
        pte |= (super::cd::ARM_LPAE_MAIR_ATTR_IDX_CACHE as u64) << ARM_LPAE_PTE_ATTRINDX_SHIFT;
    }
    if p.contains(Perms::CACHE) {
        pte |= ARM_LPAE_PTE_SH_IS;
    } else {
        pte |= ARM_LPAE_PTE_SH_OS;
    }
    if p.contains(Perms::NOEXEC) {
        pte |= ARM_LPAE_PTE_XN;
    }
    pte | ARM_LPAE_PTE_AF
}

/// The page size `iommu_pgsize()` picks for the next chunk of a mapping:
/// the largest of 1 GiB, 2 MiB and 4 KiB that `iova` and `pa` are both
/// aligned to and that fits in `len`. Its level is returned with it.
#[inline]
#[must_use]
pub const fn pgsize(iova: u64, pa: u64, len: u64, min_level: u8) -> (u64, u8) {
    let mut level = if min_level > 1 { min_level } else { 1 };
    while level < ARM_LPAE_MAX_LEVELS - 1 {
        let sz = block_size(level);
        if (iova | pa) & (sz - 1) == 0 && len >= sz {
            return (sz, level);
        }
        level += 1;
    }
    (GRANULE, ARM_LPAE_MAX_LEVELS - 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_geometry() {
        let g = Geometry::new(48).unwrap();
        assert_eq!((g.start_level(), g.pgd_bits()), (0, 9));
        let g = Geometry::new(39).unwrap();
        assert_eq!((g.start_level(), g.pgd_bits()), (1, 9));
        let g = Geometry::new(32).unwrap();
        assert_eq!((g.start_level(), g.pgd_bits()), (1, 2));
        assert!(Geometry::new(49).is_none());
        assert!(Geometry::new(24).is_none());
        assert_eq!(
            [block_size(0), block_size(1), block_size(2), block_size(3)],
            [1 << 39, 1 << 30, 1 << 21, 1 << 12]
        );
        let g = Geometry::new(48).unwrap();
        let iova = (1u64 << 39) * 3 + (1 << 30) * 5 + (1 << 21) * 7 + (1 << 12) * 11;
        assert_eq!([0, 1, 2, 3].map(|l| g.lvl_idx(iova, l)), [3, 5, 7, 11]);
        assert_eq!(pgsize(0, 0, 1 << 30, 0), (1 << 30, 1));
        assert_eq!(pgsize(1 << 21, 0, 1 << 30, 0), (1 << 21, 2));
        assert_eq!(pgsize(0, 0x1000, 1 << 30, 0), (4096, 3));
        assert_eq!(pgsize(0, 0, 1 << 30, 2), (1 << 21, 2));
    }

    #[test]
    fn linux_prot_bits() {
        let rw = prot_to_pte(Perms::READ | Perms::WRITE | Perms::CACHE);
        assert_eq!(
            rw,
            ARM_LPAE_PTE_NG
                | ARM_LPAE_PTE_AP_UNPRIV
                | (1 << 2)
                | ARM_LPAE_PTE_SH_IS
                | ARM_LPAE_PTE_AF
        );
        let ro = prot_to_pte(Perms::READ);
        assert_ne!(ro & ARM_LPAE_PTE_AP_RDONLY, 0);
        assert_eq!(ro & (3 << 8), ARM_LPAE_PTE_SH_OS);
        let x = prot_to_pte(Perms::WRITE | Perms::NOEXEC | Perms::MMIO | Perms::PRIV);
        assert_eq!(x & ARM_LPAE_PTE_AP_UNPRIV, 0);
        assert_eq!(x & ARM_LPAE_PTE_XN, ARM_LPAE_PTE_XN);
        assert_eq!((x >> 2) & 7, 2);
    }

    proptest! {
        #[test]
        fn entries_round_trip(pa in any::<u64>(), perms in 0u32..64, level in 0u8..4) {
            let prot = prot_to_pte(Perms(perms));
            let leaf = Pte::leaf(pa, prot, level);
            prop_assert!(leaf.is_leaf(level));
            prop_assert!(!leaf.is_table(level));
            prop_assert_eq!(leaf.addr(), pa & ARM_LPAE_PTE_ADDR_MASK);
            prop_assert_eq!(leaf.attrs() | ARM_LPAE_PTE_VALID, prot | ARM_LPAE_PTE_VALID);
            prop_assert_eq!(leaf.writable(), Perms(perms).contains(Perms::WRITE) || !Perms(perms).contains(Perms::READ));
            if level < 3 {
                let t = Pte::table(pa);
                prop_assert!(t.is_table(level));
                prop_assert!(!t.is_leaf(level));
                prop_assert_eq!(t.addr(), pa & ARM_LPAE_PTE_ADDR_MASK);
            }
        }

        /// The indices of every level reassemble the address.
        #[test]
        fn indices_reassemble(ias in MIN_IAS..=MAX_ADDR_BITS, iova in any::<u64>()) {
            let g = Geometry::new(ias).unwrap();
            let iova = (iova & ((1u64 << ias) - 1)) & !(GRANULE - 1);
            let mut back = 0u64;
            for l in g.start_level()..ARM_LPAE_MAX_LEVELS {
                back |= (g.lvl_idx(iova, l) as u64) << lvl_shift(l);
            }
            prop_assert_eq!(back, iova);
            prop_assert!(g.covers(iova));
        }

        /// The chosen page size divides both addresses and fits the length.
        #[test]
        fn pgsize_is_aligned(iova in any::<u64>(), pa in any::<u64>(), len in 1u64..(1 << 32), min in 0u8..4) {
            let (iova, pa, len) = (iova << 12, pa << 12, len << 12);
            let (sz, level) = pgsize(iova, pa, len, min);
            prop_assert_eq!(sz, block_size(level));
            prop_assert_eq!((iova | pa) & (sz - 1), 0);
            prop_assert!(sz <= len);
            prop_assert!(level >= min.max(1));
        }
    }
}
