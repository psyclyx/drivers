//! Caller-supplied table pages must stay addressable at every level.
use hw::{BusAddr, NopHal, dma::HostDma};
use iommu::{
    Prot,
    arm::{Domain, DomainConfig, Invalid, attrs::Tcr},
};

type Page = HostDma<Box<[u8]>>;
fn page(addr: u64) -> Page {
    HostDma::new(vec![0xff; 4096].into_boxed_slice(), BusAddr(addr))
}

#[test]
fn overlapping_and_out_of_range_tables() {
    let cfg = DomainConfig {
        asid: 5,
        ias: 39,
        oas: 36,
        coherent_walk: false,
    };
    assert!(matches!(
        Domain::<_, 3>::new(page(1 << 36), cfg),
        Err(Invalid::OutOfRange { .. })
    ));
    let mut domain = Domain::<_, 3>::new(page(0), cfg).unwrap();
    assert!(domain.give(page(0)).is_err());
    assert!(domain.give(page(1 << 36)).is_err());
    assert!(domain.give(page(4096)).is_ok());
    assert!(domain.give(page(4096)).is_err());
    assert!(domain.give(page((1 << 36) - 4096)).is_ok());
    let h = NopHal::new();
    domain
        .map(&h, 0, (1 << 36) - 4096, 4096, Prot::READ)
        .unwrap();
    assert_eq!(domain.iova_to_phys(4095).unwrap().0, (1 << 36) - 1);
    assert!(Tcr::s1_4k(65, 48, true).is_none());
}

#[test]
fn unlink_blocks_until_walk_cache_invalidation() {
    let cfg = DomainConfig {
        asid: 7,
        ias: 39,
        oas: 40,
        coherent_walk: true,
    };
    let mut domain = Domain::<_, 3>::new(page(0), cfg).unwrap();
    for i in 1..=2 {
        assert!(domain.give(page(i * 4096)).is_ok());
    }
    let h = NopHal::new();
    domain.map(&h, 0, 0x1000, 1 << 21, Prot::WRITE).unwrap();
    let flush = domain.unmap(0, 1 << 21).unwrap();
    assert!(!flush.request.leaf);
    assert_eq!(flush.stale_pages(), 1);
    assert_eq!(domain.spare_pages(), 0);
    assert_eq!(
        domain.map(&h, 0, 0, 4096, Prot::WRITE),
        Err(Invalid::NoTablePages { need: 1 })
    );
    domain.flushed(flush);
    domain.map(&h, 0, 0, 4096, Prot::WRITE).unwrap();
}
