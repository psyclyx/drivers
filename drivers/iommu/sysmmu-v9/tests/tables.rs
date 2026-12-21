//! Transactional table operations and lifecycle of unlinked tables.
use hw::{BusAddr, NopHal, dma::HostDma};
use iommu::{Domain as _, Prot};
use proptest::prelude::*;
use sysmmu_v9::{
    Block, Domain, Error, Geometry, Invalid, Permissions,
    wire::{self, LARGE, LIMIT, ROOT, SECTION, SMALL, TABLE},
};

type Memory = HostDma<Box<[u8]>>;
fn buf(bytes: usize, addr: u64) -> Memory {
    HostDma::new(vec![0x66; bytes].into_boxed_slice(), BusAddr(addr))
}
fn space<const N: usize>() -> Domain<Memory, N> {
    Domain::new(
        buf(ROOT, 0x3000_0000),
        buf(TABLE * N, 0x3004_0000),
        Geometry::SYSTEM,
    )
    .unwrap()
}
#[test]
fn reject_invalid_backing() {
    assert!(Block::new(buf(ROOT - 1, 0)).is_err());
    assert!(Block::new(buf(ROOT, 512)).is_err());
    assert!(Block::new(buf(ROOT, LIMIT - 4096)).is_err());
    assert!(Domain::<_, 2>::new(buf(ROOT, 0), buf(TABLE * 2, 8192), Geometry::SYSTEM).is_err());
    assert!(Domain::<_, 2>::new(buf(ROOT, 0), buf(TABLE, LIMIT - 8192), Geometry::SYSTEM).is_err());
    let mut d = space::<0>();
    let h = NopHal::new();
    assert_eq!(
        d.map(&h, 0, 0, SMALL, Prot::READ).unwrap_err(),
        Error::Invalid(Invalid::Pool)
    );
    assert!(d.map(&h, 0, 0, SECTION, Prot::READ).unwrap().is_none());
}
#[test]
fn granules_and_atomic_rejection() {
    let h = NopHal::new();
    let mut d = space::<2>();
    let start = SECTION - LARGE;
    let len = LARGE + SECTION + SMALL;
    assert!(
        d.map(&h, start, start, len, Prot::READ | Prot::CACHE)
            .unwrap()
            .is_none()
    );
    for (addr, size) in [(start, LARGE), (SECTION, SECTION), (2 * SECTION, SMALL)] {
        let (pa, block, pte) = d.translate(addr + size - 1).unwrap();
        assert_eq!(pa, addr + size - 1);
        assert_eq!(block, size);
        assert_eq!((pte >> if size == SECTION { 4 } else { 2 }) & 7, 5);
    }
    assert_eq!(d.free_pages(), 0);
    assert!(d.map(&h, 0, 0, SECTION, Prot::WRITE).is_err());
    assert!(d.iova_to_phys(0).is_none());
    for (iova, bytes) in [
        (start, SMALL),
        (start + SMALL, LARGE),
        (SECTION + LARGE, SMALL),
        (start, len + SMALL),
    ] {
        assert!(d.unmap(iova, bytes).is_err());
        assert_eq!(d.iova_to_phys(start), Some(start));
        assert_eq!(d.iova_to_phys(SECTION), Some(SECTION));
        assert_eq!(d.iova_to_phys(start + len - 1), Some(start + len - 1));
    }
    let f = d.unmap(start, len).unwrap();
    assert_eq!(f.stale_pages(), 2);
    assert_eq!(d.stale_pages(), 2);
    assert_eq!(
        d.map(&h, 0, 0, SMALL, Prot::READ).unwrap_err(),
        Error::Invalid(Invalid::Pool)
    );
    d.flushed(f);
    assert_eq!(d.free_pages(), 2);
    assert!(d.map(&h, start, start, len, Prot::READ).unwrap().is_none());
}
#[test]
fn partial_and_out_of_order() {
    let h = NopHal::new();
    let mut d = space::<2>();
    assert!(
        d.map(&h, 0, LIMIT - SMALL, SMALL, Prot::READ)
            .unwrap()
            .is_none()
    );
    assert_eq!(d.iova_to_phys(SMALL - 1), Some(LIMIT - 1));
    assert!(d.map(&h, SMALL, 0, SMALL, Prot::READ).unwrap().is_none());
    assert!(
        d.map(&h, LIMIT - SMALL, 0, SMALL, Prot::READ)
            .unwrap()
            .is_none()
    );
    let f = d.unmap(0, SMALL).unwrap();
    assert_eq!(f.stale_pages(), 0);
    d.flushed(f);
    let left = d.unmap(SMALL, SMALL).unwrap();
    let right = d.unmap(LIMIT - SMALL, SMALL).unwrap();
    d.flushed(right);
    assert_eq!(d.stale_pages(), 1);
    assert!(d.map(&h, 0, 0, SMALL, Prot::WRITE).unwrap().is_none());
    d.flushed(left);
    assert_eq!(d.stale_pages(), 0);
    assert!(
        d.map(&h, LIMIT - SMALL, 0, SMALL, Prot::WRITE)
            .unwrap()
            .is_none()
    );
    assert_eq!(d.free_pages(), 0);
}
#[test]
fn invalid_requests() {
    let mut d = space::<3>();
    let h = NopHal::new();
    for (va, pa, n) in [
        (1, 0, SMALL),
        (0, 3, SMALL),
        (0, 0, 0),
        (0, LIMIT, SMALL),
        (LIMIT, 0, SMALL),
        (0, 0, u64::MAX),
    ] {
        assert!(d.map(&h, va, pa, n, Prot::READ).is_err());
    }
    assert_eq!(
        d.map(&h, 0, 0, SMALL, Prot::CACHE).unwrap_err(),
        Error::Invalid(Invalid::Access)
    );
    assert_eq!(Permissions::Permissive.attributes(Prot::READ, true), Ok(48));
    assert_eq!(
        Permissions::ReadImpliesWrite.attributes(Prot::READ | Prot::CACHE | Prot::PRIV, false),
        Ok(12)
    );
    assert_eq!(Permissions::Strict.attributes(Prot::WRITE, false), Ok(8));
    assert_eq!(wire::cover(0x1654, 0x2654, 0x1000), Ok((4096, 8192, 8192)));
    assert!(wire::cover(3, 4, 12).is_err());
    assert!(wire::cover(0, 0, u64::MAX).is_err());
}
proptest! {
    #[test]
    fn address_round_trip(va in 0..(1_u64<<36),pa in 0..(1_u64<<36),mode in 0..3usize,read:bool,write:bool){
        let size=[SMALL,LARGE,SECTION][mode];
        let mask=size-1;
        let flags=Prot(u32::from(read)|(u32::from(write)<<1));
        if let Ok(bits)=Permissions::Strict.attributes(flags,size==SECTION){
            let pte=wire::leaf(pa&!mask,size,bits);
            prop_assert_eq!(wire::address(pte,size,va),(pa&!mask)|(va&mask));
            let shift=if size==SECTION{4}else{2};
            prop_assert_eq!((pte>>shift)&3,flags.0);
        }else{prop_assert!(!read && !write);}
    }
    #[test]
    fn cover_bytes(va in 0..(1_u64<<34),pages in 0..(1_u64<<20),bytes in 1..(1_u64<<30)){
        let pa=pages*4096+va%4096;
        let (base,out,len)=wire::cover(va,pa,bytes).unwrap();
        prop_assert_eq!(out+va-base,pa);
        prop_assert_eq!(len,((va%4096)+bytes).div_ceil(4096)*4096);
        let [first,last]=wire::invalidate(va,va+bytes-1);
        prop_assert_eq!(first>>8,(base>>12) as u32);
        prop_assert_eq!(last>>8,((base+len-1)>>12) as u32);
    }
}
