//! Granular edits, range validation and transaction boundaries.
use gs_s2mpu::{
    Domain, Error, Granule, Invalid, Permission,
    wire::{LIMIT, REGION},
};
use hw::{BusAddr, NopHal, dma::HostDma};
use iommu::{Domain as _, Prot};
use proptest::prelude::*;
type Memory = HostDma<Box<[u8]>>;
fn buf(len: usize, addr: u64) -> Memory {
    HostDma::new(vec![0xab; len].into_boxed_slice(), BusAddr(addr))
}
const G: u64 = 65536;

#[test]
fn reject_bad_regions_and_aliases() {
    let mut d = Domain::new(1, Granule::K64);
    for (gb, size, addr) in [
        (4, 8192, 0),
        (33, 8192, 0),
        (64, 8192, 0),
        (0, 8191, 0),
        (0, 8192, 4096),
        (0, 8192, LIMIT),
    ] {
        assert!(d.give(gb, buf(size, addr)).is_err());
    }
    d.give(0, buf(8192, 0)).unwrap();
    assert!(d.give(1, buf(8192, 0)).is_err());
    assert!(d.give(0, buf(8192, 8192)).is_err());
    for (start, len) in [
        (0, 0),
        (0, G - 1),
        (1, G),
        (4 * REGION - G, 2 * G),
        (3 * REGION, 32 * REGION),
        (LIMIT - G, 2 * G),
        (u64::MAX, G),
    ] {
        assert_eq!(
            d.protect(start, len, Permission::Read).unwrap_err(),
            Error::Invalid(Invalid::Range)
        );
    }
    let f = d.protect(63 * REGION, REGION, Permission::Write).unwrap();
    assert_eq!(f.range(), (63 * REGION, LIMIT - 1));
    assert_eq!(f.changed(), 1 << 63);
    d.complete(f).unwrap();
    assert_eq!(d.permission(LIMIT - 1), Permission::Write);
    assert_eq!(d.permission(LIMIT), Permission::None);
}
#[test]
fn map_and_unmap_are_atomic() {
    let h = NopHal::new();
    let mut d = Domain::new(9, Granule::K64);
    d.give(0, buf(8192, 0)).unwrap();
    let base = REGION - G;
    assert_eq!(
        d.map(&h, base, 0, G, Prot::READ).unwrap_err(),
        Error::Invalid(Invalid::Identity)
    );
    assert_eq!(
        d.map(&h, base, base, G, Prot::CACHE).unwrap_err(),
        Error::Invalid(Invalid::Access)
    );
    assert_eq!(
        d.map(&h, base, base, 2 * G, Prot::RW).unwrap_err(),
        Error::Invalid(Invalid::Table(1))
    );
    assert_eq!(d.iova_to_phys(base), None);
    d.give(1, buf(8192, 8192)).unwrap();
    let f = d.map(&h, base, base, 2 * G, Prot::WRITE).unwrap().unwrap();
    assert_eq!(f.changed(), 3);
    assert_eq!(
        d.unmap(base, G).unwrap_err(),
        Error::Invalid(Invalid::Pending)
    );
    d.flushed(f);
    assert_eq!(
        d.map(&h, 0, 0, REGION, Prot::RW).unwrap_err(),
        Error::Invalid(Invalid::Overlap)
    );
    assert_eq!(
        d.map(&h, base - G, base - G, 2 * G, Prot::READ)
            .unwrap_err(),
        Error::Invalid(Invalid::Overlap)
    );
    assert_eq!(
        d.unmap(base, G * 3).unwrap_err(),
        Error::Invalid(Invalid::Missing)
    );
    assert_eq!(d.permission(base), Permission::Write);
    assert_eq!(d.permission(REGION), Permission::Write);
    let f = d.unmap(base, 2 * G).unwrap();
    assert_eq!(f.changed(), 3);
    d.flushed(f);
    assert_eq!(d.iova_to_phys(base), None);
    assert_eq!(d.into_buffers().iter().flatten().count(), 2);
}
#[test]
fn split_and_recompress() {
    for g in [Granule::K4, Granule::K64] {
        let mut d = Domain::new(1, g);
        d.give(34, buf(g.table_bytes(), 0)).unwrap();
        let base = 34 * REGION;
        let a = base + 7 * g.bytes();
        for (at, len, p, changed) in [
            (base, REGION, Permission::Read, true),
            (a, 2 * g.bytes(), Permission::Write, true),
            (a, g.bytes(), Permission::Read, false),
            (a + g.bytes(), g.bytes(), Permission::Read, true),
        ] {
            let f = d.protect(at, len, p).unwrap();
            assert_eq!(f.changed() != 0, changed);
            assert_eq!(d.permission(at), p);
            assert_eq!(d.permission(at + len - 1), p);
            assert_eq!(d.permission(base), Permission::Read);
            assert_eq!(d.permission(base + REGION - 1), Permission::Read);
            d.complete(f).unwrap();
        }
        let f = d.unmap(base, REGION).unwrap();
        d.complete(f).unwrap();
        assert_eq!(d.permission(a), Permission::None);
    }
}
proptest! {
    #[test]
    fn matches_flat_permissions(changes in prop::collection::vec((0_u64..48,1_u64..16,0_u32..4),1..42)){
        let mut d=Domain::new(9,Granule::K64);
        d.give(0,buf(8192,0)).unwrap();
        let mut flat=[Permission::None;64];
        for (at,len,p) in changes{
            let permission=Permission::from_bits(p);
            let f=d.protect(at*G,len*G,permission).unwrap();
            d.complete(f).unwrap();
            flat[at as usize..(at+len)as usize].fill(permission);
        }
        for (i,p) in flat.into_iter().enumerate(){
            prop_assert_eq!(d.permission(i as u64*G+61),p);
        }
    }
}
