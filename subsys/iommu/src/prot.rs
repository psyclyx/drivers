//! What a mapping allows: Linux `include/linux/iommu.h`'s `IOMMU_*` `prot`
//! bits, with Linux's bit positions.
//!
//! Each driver turns these into its page-table format and keeps Linux's
//! choice of which bits it honours: Arm LPAE honours all six
//! (`arm_lpae_prot_to_pte()`); VT-d second-level tables honour read and
//! write only (snooping is a domain property there, not a mapping's).

hw::flags! {
    /// What a mapping allows (`int prot` of `iommu_map()`).
    pub struct Prot(u32) {
        /// The device may read.
        READ = 0, "IOMMU_READ";
        /// The device may write.
        WRITE = 1, "IOMMU_WRITE";
        /// DMA cache coherency: normal write-back, shareable memory.
        CACHE = 2, "IOMMU_CACHE";
        /// No instruction fetches.
        NOEXEC = 3, "IOMMU_NOEXEC";
        /// Device memory (MSI doorbells and the like).
        MMIO = 4, "IOMMU_MMIO";
        /// Privileged accesses only.
        PRIV = 5, "IOMMU_PRIV";
    }
}

impl Prot {
    /// Read and write.
    pub const RW: Self = Self::READ.with(Self::WRITE);

    /// Does the set allow any access at all? (`iommu_map()` refuses a
    /// mapping that does not.)
    #[inline]
    #[must_use]
    pub const fn grants_access(self) -> bool {
        self.intersects(Self::RW)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bits_are_linuxs() {
        let want = [1, 2, 4, 8, 16, 32];
        for (i, (p, _, linux)) in Prot::ALL.iter().enumerate() {
            assert_eq!(p.0, want[i], "{linux}");
        }
        assert!(Prot::READ.grants_access() && !Prot::CACHE.grants_access());
    }
}
