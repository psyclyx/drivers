//! Kani bounded proofs for the pure pieces: the page-size choice.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p pure-iommu`.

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
