//! A translation domain: one I/O address space in page tables the domain
//! value owns (Linux `struct iommu_domain` with `iommu_domain_ops`).
//!
//! The contract both drivers keep, and which this trait states:
//!
//! * [`map`](Domain::map) and [`unmap`](Domain::unmap) are synchronous,
//!   never wait and never touch a register; they are all or nothing (a
//!   refused call changes no entry).
//! * Each returns the invalidation the change owes the IOMMU's caches as a
//!   value ([`Domain::Flush`]): nothing is flushed behind the caller's
//!   back. After `unmap` the device may still reach the old pages until
//!   the flush has been applied; after `map` there is usually nothing to
//!   apply (`None`), but some units cache not-present entries (VT-d caching
//!   mode) and say so.
//! * Once a flush has completed, the caller hands it back with
//!   [`flushed`](Domain::flushed): table pages an unmap unlinked become
//!   reusable only then (Linux frees them after its synchronous
//!   `iotlb_sync`).

use hw::Barrier;

use crate::prot::Prot;

/// A translation domain.
pub trait Domain {
    /// The driver's error.
    type Error;
    /// What a table change owes the IOMMU: the driver's invalidation
    /// request (an SMMU TLBI range and the table pages behind it, a VT-d
    /// context/IOTLB/write-buffer set). Applied through an
    /// [`Invalidate`](crate::Invalidate) of the same driver.
    type Flush;

    /// The page sizes a mapping can use (Linux `pgsize_bitmap`). The
    /// smallest is the granule: every address and length passed to
    /// [`map`](Self::map)/[`unmap`](Self::unmap) is a multiple of it.
    fn page_sizes(&self) -> PageSizes;

    /// IOVA bits the domain translates: the aperture is
    /// `0..1 << iova_bits()` (Linux `geometry.aperture_end + 1`).
    fn iova_bits(&self) -> u8;

    /// Map `len` bytes at `iova` to `pa` with `prot`, in the largest pages
    /// the alignment allows (`iommu_map()`). Refused, changing nothing,
    /// when part of the range is mapped, `prot` grants no access, or the
    /// domain lacks table pages. Returns the flush the new entries need,
    /// if any (`iotlb_sync_map`).
    fn map<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        iova: u64,
        pa: u64,
        len: u64,
        prot: Prot,
    ) -> Result<Option<Self::Flush>, Self::Error>;

    /// Unmap `len` bytes at `iova` (`iommu_unmap()`). Refused, changing
    /// nothing, when part of the range is not mapped or a larger page
    /// straddles its ends. Returns the flush the cleared entries need
    /// (`iotlb_sync`).
    fn unmap(&mut self, iova: u64, len: u64) -> Result<Self::Flush, Self::Error>;

    /// `flush` has been applied and has completed: whatever it held back
    /// (table pages an unmap unlinked) may be reused.
    fn flushed(&mut self, flush: Self::Flush);

    /// The physical address `iova` translates to, by a software walk of
    /// the tables (`iova_to_phys`).
    fn iova_to_phys(&self, iova: u64) -> Option<u64>;
}

/// A set of page sizes, one bit per power of two (Linux `pgsize_bitmap`:
/// bit `n` set means `1 << n`-byte pages).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct PageSizes(pub u64);

impl PageSizes {
    /// 4 KiB.
    pub const SZ_4K: Self = Self(1 << 12);
    /// 2 MiB.
    pub const SZ_2M: Self = Self(1 << 21);
    /// 1 GiB.
    pub const SZ_1G: Self = Self(1 << 30);

    /// Union.
    #[inline]
    #[must_use]
    pub const fn with(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    /// Is a `size`-byte page in the set?
    #[inline]
    #[must_use]
    pub const fn contains(self, size: u64) -> bool {
        size.is_power_of_two() && self.0 & size != 0
    }

    /// The smallest page (the granule), if any.
    #[inline]
    #[must_use]
    pub const fn granule(self) -> Option<u64> {
        if self.0 == 0 {
            None
        } else {
            Some(1 << self.0.trailing_zeros())
        }
    }

    /// Linux `iommu_pgsize()` without its count: the largest page in the
    /// set no larger than `len` and aligned to both `iova` and `pa`.
    /// `None` when none is (an unaligned or too short request).
    #[inline]
    #[must_use]
    pub const fn pick(self, iova: u64, pa: u64, len: u64) -> Option<u64> {
        if len == 0 {
            return None;
        }
        // Sizes up to len: every bit at or below len's top bit.
        let top = len.ilog2();
        let mut sizes = self.0 & (u64::MAX >> (63 - top));
        // Sizes the addresses are aligned to: bits at or below their
        // lowest set bit (any size for address 0).
        let merge = iova | pa;
        if merge != 0 {
            sizes &= u64::MAX >> (63 - merge.trailing_zeros());
        }
        if sizes == 0 {
            None
        } else {
            Some(1 << sizes.ilog2())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// The definition, by brute force.
    fn pick_model(s: PageSizes, iova: u64, pa: u64, len: u64) -> Option<u64> {
        (0..64).rev().map(|b| 1u64 << b).find(|&sz| {
            s.0 & sz != 0 && sz <= len && iova.is_multiple_of(sz) && pa.is_multiple_of(sz)
        })
    }

    #[test]
    fn linux_cases() {
        let arm = PageSizes::SZ_4K
            .with(PageSizes::SZ_2M)
            .with(PageSizes::SZ_1G);
        assert_eq!(arm.pick(0x20_0000, 0x4020_0000, 0x40_0000), Some(1 << 21));
        assert_eq!(arm.pick(0x20_1000, 0x4020_0000, 0x40_0000), Some(1 << 12));
        assert_eq!(arm.pick(0, 0, 1 << 30), Some(1 << 30));
        assert_eq!(arm.pick(0x800, 0, 0x1000), None);
        assert_eq!(arm.pick(0, 0, 0xfff), None);
        assert_eq!(arm.granule(), Some(4096));
        assert!(arm.contains(1 << 21) && !arm.contains(3 << 20));
    }

    proptest! {
        #[test]
        fn pick_is_the_largest_fitting_page(bits: u64, iova: u64, pa: u64, len: u64) {
            let s = PageSizes(bits);
            prop_assert_eq!(s.pick(iova, pa, len), pick_model(s, iova, pa, len));
        }

        #[test]
        fn pick_on_page_aligned_input(sh in 12u32..40, iova in 0u64..1 << 20, pa in 0u64..1 << 20, len in 1u64..1 << 20) {
            let s = PageSizes::SZ_4K.with(PageSizes::SZ_2M).with(PageSizes::SZ_1G);
            let (iova, pa, len) = (iova << sh, pa << sh, len << 12);
            prop_assert_eq!(s.pick(iova, pa, len), pick_model(s, iova, pa, len));
        }
    }
}
