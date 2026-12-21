//! ARM LPAE geometry and descriptors for both SMMU generations.
use super::pte::{
    ARM_LPAE_MAX_LEVELS, ARM_LPAE_PTE_ADDR_MASK, ARM_LPAE_PTE_AP_RDONLY, ARM_LPAE_PTE_AP_UNPRIV,
    ARM_LPAE_PTE_VALID, Geometry, MAX_ADDR_BITS, MIN_IAS, Pte, lvl_shift, pgsize, prot_to_pte,
};
use crate::Prot;

/// For every input address size the table geometry has a root of at most
/// one page, and the per-level indices of any IOVA are in range and
/// reassemble it.
#[kani::proof]
#[kani::unwind(5)]
fn page_table_indices() {
    let ias: u8 = kani::any();
    kani::assume(ias >= MIN_IAS && ias <= MAX_ADDR_BITS);
    let g = Geometry::new(ias).unwrap();
    assert!(g.pgd_bits() >= 1 && g.pgd_bits() <= 9);
    assert!(g.start_level() < ARM_LPAE_MAX_LEVELS);
    let iova: u64 = kani::any();
    kani::assume(iova >> ias == 0 && iova & 0xfff == 0);
    let mut back = 0u64;
    let mut l = g.start_level();
    while l < ARM_LPAE_MAX_LEVELS {
        let idx = g.lvl_idx(iova, l);
        assert!(idx < 512);
        if l == g.start_level() {
            assert!(idx < 1 << g.pgd_bits());
        }
        assert!(g.max_entries(iova, l) >= 1);
        back |= (idx as u64) << lvl_shift(l);
        l += 1;
    }
    assert_eq!(back, iova);
}

/// Leaf and table descriptors decode to what was encoded at every level,
/// and the permission bits follow the requested `Prot`.
#[kani::proof]
fn page_table_entries() {
    let pa: u64 = kani::any();
    let perms: u32 = kani::any();
    let level: u8 = kani::any();
    kani::assume(level < ARM_LPAE_MAX_LEVELS);
    let p = Prot(perms & 0x3f);
    let prot = prot_to_pte(p);
    let leaf = Pte::leaf(pa, prot, level);
    assert!(leaf.is_leaf(level) && !leaf.is_table(level));
    assert_eq!(leaf.addr(), pa & ARM_LPAE_PTE_ADDR_MASK);
    assert_eq!(leaf.0 & ARM_LPAE_PTE_VALID, ARM_LPAE_PTE_VALID);
    assert_eq!(
        leaf.0 & ARM_LPAE_PTE_AP_RDONLY != 0,
        p.contains(Prot::READ) && !p.contains(Prot::WRITE)
    );
    assert_eq!(
        leaf.0 & ARM_LPAE_PTE_AP_UNPRIV != 0,
        !p.contains(Prot::PRIV)
    );
    if level < ARM_LPAE_MAX_LEVELS - 1 {
        let t = Pte::table(pa);
        assert!(t.is_table(level) && !t.is_leaf(level));
        assert_eq!(t.addr(), pa & ARM_LPAE_PTE_ADDR_MASK);
    }
}

/// The page size picked for a chunk divides both addresses and fits the
/// remaining length (`iommu_pgsize()`).
#[kani::proof]
#[kani::unwind(5)]
fn page_sizes_fit() {
    let iova: u64 = kani::any();
    let pa: u64 = kani::any();
    let len: u64 = kani::any();
    kani::assume(iova & 0xfff == 0 && pa & 0xfff == 0 && len & 0xfff == 0 && len > 0);
    for min in 0..ARM_LPAE_MAX_LEVELS {
        let (sz, level) = pgsize(iova, pa, len, min);
        assert!(matches!(
            (sz, level),
            (0x1000, 3) | (0x20_0000, 2) | (0x4000_0000, 1)
        ));
        assert!(level >= min);
        assert_eq!((iova | pa) & (sz - 1), 0);
        assert!(sz <= len);
    }
}
