//! Kani bounded proofs for the pure pieces: the page-size choice.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-iommu`.

#![allow(dead_code)]

use crate::domain::PageSizes;

/// `iommu_pgsize()`: for any set, addresses and length, the chosen page is
/// in the set, no longer than `len`, aligned to both addresses, and no
/// larger member of the set is all three; `None` exactly when no member
/// is.
#[kani::proof]
#[kani::unwind(65)]
fn page_size_choice_is_the_largest_fitting() {
    let s = PageSizes(kani::any());
    let iova: u64 = kani::any();
    let pa: u64 = kani::any();
    let len: u64 = kani::any();
    let fits = |sz: u64| s.0 & sz != 0 && sz <= len && iova & (sz - 1) == 0 && pa & (sz - 1) == 0;
    let got = s.pick(iova, pa, len);
    if let Some(sz) = got {
        assert!(sz.is_power_of_two());
        assert!(fits(sz));
    }
    let mut b = 0u32;
    while b < 64 {
        let sz = 1u64 << b;
        if fits(sz) {
            assert!(matches!(got, Some(g) if g >= sz));
        }
        b += 1;
    }
}

/// The granule is the smallest member.
#[kani::proof]
fn granule_is_the_smallest() {
    let s = PageSizes(kani::any());
    match s.granule() {
        None => assert!(s.0 == 0),
        Some(g) => {
            assert!(s.contains(g));
            assert!(s.0 & (g - 1) == 0);
        }
    }
}

/// A successful expansion includes the exact requested bytes, with
/// matching offsets and less than one spare page at either end.
#[kani::proof]
fn cover_page_span() {
    use crate::{Prot, lease::Mapping};
    let iova: u64 = kani::any();
    let pa: u64 = kani::any();
    let bytes: u64 = kani::any();
    let shift: u8 = kani::any();
    kani::assume(shift < 64);
    let page = 1u64 << shift;
    if let Ok(m) = Mapping::cover(iova, pa, bytes, Prot::RW, page) {
        assert!(bytes > 0 && m.len > 0);
        assert_eq!((m.iova | m.pa | m.len) & (page - 1), 0);
        assert!(m.iova <= iova && m.pa <= pa);
        let offset = iova - m.iova;
        assert!(offset < page);
        assert_eq!(offset, pa - m.pa);
        assert!(m.len >= offset + bytes);
        assert!(m.len - (offset + bytes) < page);
        assert!(m.iova + m.len >= iova + bytes && m.pa + m.len >= pa + bytes);
    }
}

/// Overlap never wraps around the end of the physical address type.
#[kani::proof]
fn lease_overlap() {
    use crate::lease::Mapping;
    let a = Mapping {
        iova: kani::any(),
        len: kani::any(),
        ..Mapping::EMPTY
    };
    let b = Mapping {
        iova: kani::any(),
        len: kani::any(),
        ..Mapping::EMPTY
    };
    let start = u128::from(a.iova.max(b.iova));
    let end = (u128::from(a.iova) + u128::from(a.len)).min(u128::from(b.iova) + u128::from(b.len));
    assert_eq!(a.overlaps(b), start < end);
    assert_eq!(a.overlaps(b), b.overlaps(a));
}

#[kani::proof]
fn dma_subrange_stays_inside_both_intervals() {
    let m = crate::lease::Mapping {
        iova: kani::any(),
        pa: kani::any(),
        len: kani::any(),
        prot: crate::Prot::RW,
    };
    let physical: u64 = kani::any();
    let bytes: u64 = kani::any();
    if let Some(address) = m.dma_address(physical, bytes) {
        assert!(bytes > 0);
        assert!(physical >= m.pa);
        assert!(address.0 >= m.iova);
        assert_eq!(address.0 - m.iova, physical - m.pa);
        assert!(physical + bytes - m.pa <= m.len);
        assert!(address.0 + bytes - m.iova <= m.len);
    }
}
