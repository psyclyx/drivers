//! AMD v1 I/O page-table entries and the index arithmetic of a walk (AMD
//! IOMMU specification §2.2.3 "I/O Page Tables for Host Translations";
//! Linux `drivers/iommu/generic_pt/fmt/amdv1.h`: `AMDV1PT_FMT_*`,
//! `amdv1pt_install_leaf_entry()`, `amdv1pt_install_table()`,
//! `amdv1pt_entry_oa()`, `amdv1pt_possible_sizes()`).
//!
//! Levels are the specification's, counted from the leaf: a level-1 entry
//! maps 4 KiB, a level-2 entry 2 MiB or points at a level-1 table, and so
//! on; a domain of mode `m` has its top table at level `m`. Linux's
//! generic page-table code numbers the same levels from 0.
//!
//! A page of any power-of-two size from 4 KiB up (but 512 GiB, "not
//! supported due to a hardware bug") is mapped at the highest level whose
//! entry size does not exceed it: a page of exactly that size is one entry
//! with next level 0; a larger one is `2^n` consecutive identical entries
//! with next level 7, whose address field carries the size as a run of
//! ones above bit 12 (Table 14, "Example Page Size Encodings").

/// Bytes per entry.
pub const PTE_SIZE: usize = 8;
/// Entries per table (`PT_TABLEMEM_LG2SZ - ilog2(sizeof(u64))` = 9 bits).
pub const PTES_PER_TABLE: u64 = 512;
/// The granule (`PT_GRANULE_LG2SZ`).
pub const PAGE_SHIFT: u32 = 12;
/// Index bits per level.
pub const LEVEL_STRIDE: u32 = 9;
/// The deepest table a DTE can name (`PAGE_MODE_6_LEVEL`).
pub const MAX_MODE: u8 = 6;
/// The highest level whose entries may be leaves: every level but the
/// sixth (`amdv1pt_can_have_leaf()`: "The top most level cannot have
/// translation entries").
pub const MAX_LEAF_LEVEL: u8 = 5;

/// `AMDV1PT_FMT_PR`.
pub const PTE_PR: u64 = 1 << 0;
/// `AMDV1PT_FMT_D` (dirty).
pub const PTE_D: u64 = 1 << 6;
/// `AMDV1PT_FMT_NEXT_LEVEL` shift (bits 11:9).
pub const PTE_NL_SHIFT: u32 = 9;
/// `AMDV1PT_FMT_OA`: bits 51:12.
pub const PTE_OA_MASK: u64 = 0x000f_ffff_ffff_f000;
/// `AMDV1PT_FMT_FC`: force coherent.
pub const PTE_FC: u64 = 1 << 60;
/// `AMDV1PT_FMT_IR`.
pub const PTE_IR: u64 = 1 << 61;
/// `AMDV1PT_FMT_IW`.
pub const PTE_IW: u64 = 1 << 62;
/// `AMDV1PT_FMT_NL_SIZE`: a leaf whose size is encoded in its address.
pub const NL_SIZE: u8 = 7;
/// 512 GiB, which no leaf may be.
pub const SZ_512G: u64 = 1 << 39;

/// Read and write permission bits of a leaf (`IR`, `IW`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Perms {
    /// `IR`.
    pub read: bool,
    /// `IW`.
    pub write: bool,
}

impl Perms {
    /// Read and write.
    pub const RW: Self = Self {
        read: true,
        write: true,
    };
    /// Does it allow anything?
    #[must_use]
    pub const fn grants_access(self) -> bool {
        self.read || self.write
    }
    const fn bits(self) -> u64 {
        (if self.read { PTE_IR } else { 0 }) | (if self.write { PTE_IW } else { 0 })
    }
}

/// One v1 page-table entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Pte(pub u64);

impl Pte {
    /// The empty entry.
    pub const NONE: Self = Self(0);

    /// A directory entry pointing at the level-`next` table at `table`
    /// (`amdv1pt_install_table()`: `IR` and `IW` set, since permissions
    /// are ANDed down the walk and the leaf decides).
    #[must_use]
    pub const fn table(table: u64, next: u8) -> Self {
        Self(
            PTE_PR
                | (((next & 7) as u64) << PTE_NL_SHIFT)
                | (table & PTE_OA_MASK)
                | PTE_IR
                | PTE_IW,
        )
    }

    /// The leaf entry for a `2^size_lg2`-byte page at `pa` placed at
    /// `level` (`amdv1pt_install_leaf_entry()`; Linux sets `FC` on every
    /// leaf of a v1 domain, `PT_FEAT_AMDV1_FORCE_COHERENCE`). A page of the
    /// level's own size gets next level 0; a larger one next level 7 and
    /// the size encoded in the address. `pa` must be aligned to the page.
    #[must_use]
    pub const fn leaf(pa: u64, size_lg2: u32, level: u8, perms: Perms) -> Self {
        let base = PTE_PR | (pa & PTE_OA_MASK) | PTE_FC | perms.bits();
        if size_lg2 <= level_shift(level) {
            Self(base)
        } else {
            // oalog2_to_int(size_lg2 - 12 - 1) - 1, in the OA field.
            let ones = ((1u64 << (size_lg2 - PAGE_SHIFT - 1)) - 1) << PAGE_SHIFT;
            Self(base | ((NL_SIZE as u64) << PTE_NL_SHIFT) | ones)
        }
    }

    /// `PR`.
    #[must_use]
    pub const fn is_present(self) -> bool {
        self.0 & PTE_PR != 0
    }
    /// The next-level field.
    #[must_use]
    pub const fn next_level(self) -> u8 {
        (self.0 >> PTE_NL_SHIFT & 7) as u8
    }
    /// A present leaf at `level` (`amdv1pt_load_entry_raw()`: level 1, or
    /// next level 0 or 7).
    #[must_use]
    pub const fn is_leaf(self, level: u8) -> bool {
        self.is_present() && (level <= 1 || self.next_level() == 0 || self.next_level() == NL_SIZE)
    }
    /// The address field.
    #[must_use]
    pub const fn addr(self) -> u64 {
        self.0 & PTE_OA_MASK
    }
    /// The permissions.
    #[must_use]
    pub const fn perms(self) -> Perms {
        Perms {
            read: self.0 & PTE_IR != 0,
            write: self.0 & PTE_IW != 0,
        }
    }
    /// `log2` of the bytes a leaf at `level` maps (QEMU
    /// `PTE_LARGE_PAGE_SIZE`: for next level 7, one more than the run of
    /// ones from bit 12, plus one).
    #[must_use]
    pub const fn page_lg2(self, level: u8) -> u32 {
        if self.next_level() == NL_SIZE {
            (self.0 | 0xfff).trailing_ones() + 1
        } else {
            level_shift(level)
        }
    }
    /// The first byte of the page a leaf maps (`amdv1pt_entry_oa()`: the
    /// size bits cleared).
    #[must_use]
    pub const fn page_addr(self, level: u8) -> u64 {
        let lg2 = self.page_lg2(level);
        if lg2 >= 52 {
            0
        } else {
            self.addr() & !((1u64 << lg2) - 1)
        }
    }
}

/// Bits below `level`'s index: 12 for level 1, 21 for level 2, ...
#[must_use]
pub const fn level_shift(level: u8) -> u32 {
    PAGE_SHIFT + (level as u32 - 1) * LEVEL_STRIDE
}

/// Bytes one entry at `level` covers.
#[must_use]
pub const fn level_size(level: u8) -> u64 {
    1 << level_shift(level)
}

/// Index of `iova`'s entry in its level-`level` table (QEMU
/// `PT_LEVEL_INDEX`).
#[must_use]
pub const fn level_index(iova: u64, level: u8) -> usize {
    ((iova >> level_shift(level)) & (PTES_PER_TABLE - 1)) as usize
}

/// IOVA bits a mode-`mode` table translates (QEMU `PT_LEVEL_MAX_ADDR`):
/// 21 + 9 per level up to 64.
#[must_use]
pub const fn mode_bits(mode: u8) -> u32 {
    let b = PAGE_SHIFT + mode as u32 * LEVEL_STRIDE;
    if b > 64 { 64 } else { b }
}

/// The shallowest mode whose table covers `bits` of IOVA (at least 1).
#[must_use]
pub const fn mode_for(bits: u32) -> u8 {
    let mut m = 1;
    while m < MAX_MODE && mode_bits(m) < bits {
        m += 1;
    }
    m
}

/// The level a `2^size_lg2`-byte leaf goes in: the highest whose entry
/// size does not exceed it.
#[must_use]
pub const fn leaf_level(size_lg2: u32) -> u8 {
    ((size_lg2 - PAGE_SHIFT) / LEVEL_STRIDE + 1) as u8
}

/// How many consecutive entries a `2^size_lg2`-byte leaf fills (QEMU
/// `PAGE_SIZE_PTE_COUNT`).
#[must_use]
pub const fn leaf_entries(size_lg2: u32) -> usize {
    1 << ((size_lg2 - PAGE_SHIFT) % LEVEL_STRIDE)
}

/// Linux `amdv1pt_possible_sizes()` summed over a mode-`mode` table's
/// levels: every power of two from 4 KiB up to half the IOVA space (a top
/// table entry's replicas fill at most 256 slots; 52 bits of output
/// address at most), except 512 GiB. Bit `n` set means `2^n`-byte pages.
#[must_use]
pub const fn page_sizes(mode: u8) -> u64 {
    let top = if mode > MAX_LEAF_LEVEL {
        MAX_LEAF_LEVEL
    } else {
        mode
    };
    let mut hi = level_shift(top) + LEVEL_STRIDE - 1;
    if hi > 51 {
        hi = 51;
    }
    let all = (u64::MAX >> (63 - hi)) & !((1u64 << PAGE_SHIFT) - 1);
    all & !SZ_512G
}

/// Two addresses share their level-`level` table exactly when their keys
/// are equal.
#[must_use]
pub const fn table_key(iova: u64, level: u8) -> u64 {
    let shift = level_shift(level) + LEVEL_STRIDE;
    if shift >= 64 { 0 } else { iova >> shift }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn entries() {
        let l = Pte::leaf(0x1234_5000, 12, 1, Perms::RW);
        assert_eq!(l.0, 0x1234_5001 | PTE_FC | PTE_IR | PTE_IW);
        assert!(l.is_leaf(1));
        assert_eq!((l.page_lg2(1), l.page_addr(1)), (12, 0x1234_5000));
        let t = Pte::table(0x9000, 1);
        assert_eq!(t.0, 0x9201 | PTE_IR | PTE_IW);
        assert!(!t.is_leaf(2));
        // A 2 MiB page at level 2: next level 0.
        let m = Pte::leaf(0x4020_0000, 21, 2, Perms::RW);
        assert_eq!(
            (m.next_level(), m.page_lg2(2), m.page_addr(2)),
            (0, 21, 0x4020_0000)
        );
        // A 32 KiB page at level 1: next level 7, address bits 13:12 = 11.
        let k = Pte::leaf(
            0x8_0000,
            15,
            1,
            Perms {
                read: true,
                write: false,
            },
        );
        assert_eq!(k.next_level(), NL_SIZE);
        assert_eq!(k.addr(), 0x8_3000);
        assert_eq!((k.page_lg2(1), k.page_addr(1)), (15, 0x8_0000));
        assert_eq!((leaf_level(15), leaf_entries(15)), (1, 8));
        assert_eq!((leaf_level(21), leaf_entries(21)), (2, 1));
        assert_eq!((leaf_level(30), leaf_entries(30)), (3, 1));
        assert_eq!((leaf_level(29), leaf_entries(29)), (2, 256));
    }

    #[test]
    fn modes_and_sizes() {
        assert_eq!(mode_bits(3), 39);
        assert_eq!(mode_bits(4), 48);
        assert_eq!(mode_bits(6), 64);
        assert_eq!(mode_for(39), 3);
        assert_eq!(mode_for(40), 4);
        assert_eq!(mode_for(64), 6);
        assert_eq!(level_index(0x1234_5678_9000, 1), 0x189);
        // Mode 3: 4 KiB up to 256 GiB, no 512 GiB.
        assert_eq!(page_sizes(3), ((1u64 << 39) - 1) & !0xfff);
        let s6 = page_sizes(6);
        assert_eq!(s6 & SZ_512G, 0);
        assert_eq!(s6 >> 51, 1);
        assert_eq!(s6 & 0xfff, 0);
    }
}
