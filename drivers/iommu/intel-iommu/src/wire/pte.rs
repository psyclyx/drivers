//! Second-level paging entries and the index arithmetic of a walk (VT-d
//! §9.8; Linux `iommu.h` `struct dma_pte`, `DMA_PTE_*`,
//! `level_to_offset_bits()`, `pfn_level_offset()`).
//!
//! Levels count from the leaf: level 1 entries map 4 KiB pages, level 2
//! entries map 2 MiB (with `PS`) or point at a level-1 table, level 3
//! entries 1 GiB, and so on up to the table depth of the domain's
//! [`Agaw`](super::caps::Agaw).

use super::caps::{LEVEL_STRIDE, VTD_PAGE_SHIFT};

hw::flags! {
    /// Access a mapping grants: the low bits of a second-level entry
    /// (Linux `DMA_PTE_READ`, `DMA_PTE_WRITE`, `DMA_PTE_SNP`).
    pub struct Perms(u64) {
        /// Reads (and the read half of atomics) are allowed.
        READ = 0, "DMA_PTE_READ";
        /// Writes are allowed.
        WRITE = 1, "DMA_PTE_WRITE";
        /// Force snooping of the access (only with `ECAP.SC`).
        SNOOP = 11, "DMA_PTE_SNP";
    }
}

impl Perms {
    /// Read and write.
    pub const RW: Self = Self::READ.with(Self::WRITE);
    /// Does the set allow any access at all?
    #[must_use]
    pub const fn grants_access(self) -> bool {
        self.intersects(Self::RW)
    }
}

/// `DMA_PTE_LARGE_PAGE`: the entry maps a page at its level instead of
/// pointing at the next table.
pub const DMA_PTE_LARGE_PAGE: u64 = 1 << 7;
/// Address bits of an entry: 51:12 (the host address width can be at most
/// 52 bits).
pub const PTE_ADDR_MASK: u64 = 0x000f_ffff_ffff_f000;
/// Entries per table.
pub const PTES_PER_TABLE: u64 = 1 << LEVEL_STRIDE;
/// Bytes per entry.
pub const PTE_SIZE: usize = 8;

/// One second-level paging entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Pte(pub u64);

impl Pte {
    /// The empty (not-present) entry.
    pub const NONE: Self = Self(0);

    /// A leaf mapping `pa` with `perms`; `large` sets `PS` (a leaf above
    /// level 1).
    #[must_use]
    pub const fn leaf(pa: u64, perms: Perms, large: bool) -> Self {
        let ps = if large { DMA_PTE_LARGE_PAGE } else { 0 };
        Self((pa & PTE_ADDR_MASK) | (perms.0 & (Perms::RW.0 | Perms::SNOOP.0)) | ps)
    }
    /// A non-leaf entry pointing at the table at `table`. Linux sets read
    /// and write on every non-leaf entry so only the leaf decides access.
    #[must_use]
    pub const fn table(table: u64) -> Self {
        Self((table & PTE_ADDR_MASK) | Perms::RW.0)
    }
    /// Present: read or write set (`dma_pte_present()`).
    #[must_use]
    pub const fn is_present(self) -> bool {
        self.0 & Perms::RW.0 != 0
    }
    /// `PS` set (`dma_pte_superpage()`).
    #[must_use]
    pub const fn is_large(self) -> bool {
        self.0 & DMA_PTE_LARGE_PAGE != 0
    }
    /// The address field (`dma_pte_addr()`).
    #[must_use]
    pub const fn addr(self) -> u64 {
        self.0 & PTE_ADDR_MASK
    }
    /// The permission bits.
    #[must_use]
    pub const fn perms(self) -> Perms {
        Perms(self.0 & (Perms::RW.0 | Perms::SNOOP.0))
    }
}

/// Bits of an address below the index of `level` (`level_to_offset_bits()`
/// plus the page shift): 12 for level 1, 21 for level 2, ...
#[must_use]
pub const fn level_shift(level: u8) -> u32 {
    VTD_PAGE_SHIFT + (level as u32 - 1) * LEVEL_STRIDE
}

/// Bytes one entry at `level` covers: 4 KiB, 2 MiB, 1 GiB, 512 GiB, 256 TiB.
#[must_use]
pub const fn level_size(level: u8) -> u64 {
    1 << level_shift(level)
}

/// Index of `iova`'s entry in its level-`level` table
/// (`pfn_level_offset()`).
#[must_use]
pub const fn level_index(iova: u64, level: u8) -> usize {
    ((iova >> level_shift(level)) & (PTES_PER_TABLE - 1)) as usize
}

/// The level at which to map the next piece of `iova..iova + len` onto
/// `pa`: the highest level `<= top` whose page size divides both addresses
/// and fits in `len`, among level 1 and the levels `large` allows (bit 0 =
/// level 2, bit 1 = level 3; Linux `hardware_largepage_caps()`).
///
/// `iova`, `pa` and `len` must be 4 KiB multiples with `len > 0`; the
/// result is then in `1..=top` and its page size divides `iova` and `pa`
/// and is at most `len`.
#[must_use]
pub const fn chunk_level(iova: u64, pa: u64, len: u64, large: u8, top: u8) -> u8 {
    let mut level = 3;
    while level > 1 {
        let allowed = large & (1 << (level - 2)) != 0;
        let size = level_size(level);
        if allowed && level < top && (iova | pa) & (size - 1) == 0 && len >= size {
            return level;
        }
        level -= 1;
    }
    1
}

/// Byte offset of `level`'s table key for `iova`: two addresses share the
/// level-`level` table exactly when their keys are equal.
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
        let l = Pte::leaf(0x1234_5000, Perms::READ, false);
        assert_eq!(l.0, 0x1234_5001);
        assert!(l.is_present() && !l.is_large());
        assert_eq!(l.perms(), Perms::READ);
        let big = Pte::leaf(0x4000_0000, Perms::RW, true);
        assert_eq!(big.0, 0x4000_0083);
        assert_eq!(Pte::table(0x9000).0, 0x9003);
        assert!(!Pte::NONE.is_present());
    }

    #[test]
    fn levels() {
        assert_eq!(level_size(1), 4096);
        assert_eq!(level_size(2), 2 << 20);
        assert_eq!(level_size(3), 1 << 30);
        assert_eq!(level_index(0x1234_5678_9000, 1), 0x189);
        assert_eq!(level_index(0x40_0000, 2), 2);
        assert_eq!(chunk_level(0x20_0000, 0x40_0000, 0x40_0000, 0b01, 4), 2);
        assert_eq!(chunk_level(0x20_0000, 0x40_1000, 0x40_0000, 0b11, 4), 1);
        assert_eq!(chunk_level(0x4000_0000, 0x8000_0000, 1 << 30, 0b11, 4), 3);
        assert_eq!(chunk_level(0x4000_0000, 0x8000_0000, 1 << 30, 0b01, 4), 2);
        assert_eq!(chunk_level(0x4000_0000, 0x8000_0000, 1 << 30, 0b11, 3), 2);
        assert_eq!(chunk_level(0, 0, 4096, 0b11, 4), 1);
    }
}
