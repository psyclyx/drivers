//! Verify a separate master's DMA view without a bridge dependency.
use hw::{BusAddr, Segment};
use iommu::{Prot, lease::Mapping};
use iommu_model::CaptureError;
use sim::{DmaAccess, Sim};
use sysmmu_v9::{
    Block, Config, Controller, Domain, Geometry,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::{Abort, Model, REQUEST, WalkError, dma_pages};

const DEVICE: BusAddr = BusAddr(0x30000);
const ENTRY: Mapping = Mapping {
    iova: 0x2_8100_0000,
    pa: 0x3_5000_0000,
    len: 8192,
    prot: Prot::READ,
};
fn arrive(a: BusAddr) -> Option<u64> {
    ENTRY.iova.checked_add(a.0 - DEVICE.0)
}

#[test]
fn page_snapshot_checks_bridge_domain_and_final_byte() {
    let s = Sim::new(Model::default(), sim::DMA_BASE);
    let block = Block::new(s.alloc(ROOT, 4096)).unwrap();
    let mut c = Controller::new(
        s.mmio(),
        &block,
        Config {
            vids: 2,
            ..Config::SYSTEM
        },
    );
    let mut domain =
        Domain::<_, 1>::new(s.alloc(ROOT, 4096), s.alloc(TABLE, 1024), Geometry::SYSTEM).unwrap();
    let base = |_: Mapping| Some(DEVICE);
    assert!(matches!(
        dma_pages(&s, REQUEST, &[ENTRY], base, arrive),
        Err(CaptureError::Walk(WalkError::Inactive))
    ));
    c.start(&s).unwrap();
    c.attach(&s, 2, &domain).unwrap();
    assert!(
        domain
            .map(&s, ENTRY.iova, ENTRY.pa, ENTRY.len, ENTRY.prot)
            .unwrap()
            .is_none()
    );
    let pages = dma_pages(&s, REQUEST, &[ENTRY], base, arrive).unwrap();
    let end = Segment::new(DEVICE.offset(8191), 1);
    assert_eq!(
        pages.lookup(end, DmaAccess::Read),
        Some(Segment::new(BusAddr(ENTRY.pa + 8191), 1))
    );
    assert_eq!(pages.lookup(end, DmaAccess::Write), None);
    assert!(
        matches!(dma_pages(&s,REQUEST,&[ENTRY],base,|a|if a==end.addr {None}else{arrive(a)}),Err(CaptureError::Walk(WalkError::Aperture(a))) if a==end.addr)
    );
    let wrong = Mapping {
        pa: ENTRY.pa + 4096,
        ..ENTRY
    };
    assert!(matches!(
        dma_pages(&s, REQUEST, &[wrong], base, arrive),
        Err(CaptureError::Address { .. })
    ));
    let wide = Mapping {
        prot: Prot::RW,
        ..ENTRY
    };
    assert!(matches!(
        dma_pages(&s, REQUEST, &[wide], base, arrive),
        Err(CaptureError::Walk(WalkError::Translation(
            Abort::Permission
        )))
    ));
    s.with_device(|m, _| m.vanish());
    assert!(matches!(
        dma_pages(&s, REQUEST, &[ENTRY], base, arrive),
        Err(CaptureError::Walk(WalkError::Inactive))
    ));
}
