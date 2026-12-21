//! A shared high-address first-stage domain backed by an independent
//! stage-2 protection table. All path assignments are synthetic.

use gs_s2mpu::{self as s2, Granule, Permission};
use hw::{BusAddr, Mmio, Segment};
use iommu::{
    Access, Prot, inv,
    lease::{Lease, Mapping},
};
use iommu_model::CaptureError;
use sim::{DMA_BASE, DmaAccess, Sim, SimDma};
use sysmmu_v9::{
    Block, Config, Controller, Domain, Geometry, Permissions,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::{
    Abort, REQUEST, Request, WalkError,
    protected::{Fault, Group, Injection, ModelConfig},
};

const PAGE: u64 = 4096;
const ENTRY: Mapping = Mapping {
    iova: 0x2_0040_0000,
    pa: 0x9_2000_0000,
    len: PAGE * 2,
    prot: Prot::READ,
};
const STREAMS: [Request; 2] = [
    Request {
        vid: 0,
        pmmu: 0,
        address: ENTRY.iova,
        ..REQUEST
    },
    Request {
        vid: 0,
        sid: 53,
        address: ENTRY.iova,
        ..REQUEST
    },
];
type Ports = Group<2>;
type Buffer = SimDma<Ports>;

fn tree(s: &Sim<Ports>) -> Domain<Buffer, 1> {
    Domain::new(
        s.alloc(ROOT, 4096),
        s.alloc(TABLE, 1024),
        Geometry {
            permissions: Permissions::ReadImpliesWrite,
            ..Geometry::SYSTEM
        },
    )
    .unwrap()
}

#[test]
fn all_ports_require_translation_and_protection_through_revocation() {
    let s = Sim::new(Ports::default(), DMA_BASE);
    let block = Block::new(s.alloc(ROOT, 4096)).unwrap();
    let mut domain = tree(&s);
    let map = [ENTRY];
    let mut lease = Lease::new(&domain, &map).unwrap();
    let mut first =
        [0, 1].map(|i| Controller::new(Ports::registers(&s, i).unwrap().0, &block, Config::SYSTEM));
    let mut second = [0, 1].map(|i| {
        s2::Controller::new(
            Ports::registers(&s, i).unwrap().1,
            &[],
            s2::Config::EMBEDDED,
        )
    });
    let mut rights = s2::Domain::new(82, Granule::K4);
    let size = Granule::K4.table_bytes();
    assert!(
        rights
            .give((ENTRY.pa >> 30) as u8, s.alloc(size, size as u64))
            .is_ok()
    );
    let capture = || Ports::dma_pages(&s, STREAMS, &map);
    assert!(matches!(
        capture(),
        Err(CaptureError::Walk(Fault::Translation(
            0,
            WalkError::Inactive
        )))
    ));
    for c in &mut first {
        c.start(&s).unwrap();
        c.attach(&s, 1, &domain).unwrap();
    }
    s.run(lease.activate(&s, &mut domain, &mut inv::Group::new(&mut first).unwrap()))
        .unwrap();
    assert!(matches!(
        capture(),
        Err(CaptureError::Walk(Fault::Inactive(0)))
    ));
    for p in &mut second {
        s.run(p.start(&s)).unwrap();
        s.run(p.attach(&s, 0, &rights)).unwrap();
    }
    let grant = rights
        .protect(ENTRY.pa, ENTRY.len, Permission::Read)
        .unwrap();
    s.run(s2::sync_group(&mut second, &s, &grant)).unwrap();
    rights.complete(grant).unwrap();
    let pages = capture().unwrap();
    let end = ENTRY.len - 1;
    let access = Segment::new(BusAddr(ENTRY.iova + end), 1);
    assert_eq!(
        pages.lookup(access, DmaAccess::Read),
        Some(Segment::new(BusAddr(ENTRY.pa + end), 1))
    );
    assert_eq!(pages.lookup(access, DmaAccess::Write), None);
    // Stage one expands read to read/write. The protection unit
    // independently rejects a write and identifies the originating port.
    let q = Request {
        access: Access::Write,
        ..STREAMS[1]
    };
    assert_eq!(
        s.with_device(|g, cx| g.check(cx, 1, q)),
        Err(Fault::Protection(1, gs_s2mpu_model::Abort::Permission))
    );
    assert!(s.irq_asserted());
    let event = second[1].irq_handle().unwrap().take_irq().unwrap().unwrap();
    assert_eq!(
        (event.address, event.pmmu(), event.sid()),
        (ENTRY.pa, q.pmmu, q.sid)
    );
    let (key, fault) = second[1].on_irq(event).unwrap();
    assert_eq!(key, Some(82));
    assert_eq!(fault.access, Access::Write);
    assert!(!s.irq_asserted());

    let revoke = rights
        .protect(ENTRY.pa + PAGE, PAGE, Permission::None)
        .unwrap();
    s.run(s2::sync_group(&mut second, &s, &revoke)).unwrap();
    rights.complete(revoke).unwrap();
    assert!(matches!(
        capture(),
        Err(CaptureError::Walk(Fault::Protection(0, _)))
    ));
    let e = second[0].irq_handle().unwrap().take_irq().unwrap().unwrap();
    assert_eq!(e.address, ENTRY.pa + PAGE);
    second[0].on_irq(e).unwrap();
    s.run(lease.release(&s, &mut domain, &mut inv::Group::new(&mut first).unwrap()))
        .unwrap();
    assert_eq!(domain.free_pages(), 1);
    for (i, c) in first.iter_mut().enumerate() {
        assert_eq!(
            s.with_device(|g, cx| g.check(cx, i, STREAMS[i])),
            Err(Fault::Translation(i, WalkError::Translation(Abort::Page)))
        );
        let e = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
        assert_eq!(e.address(), ENTRY.iova);
        c.on_irq(e).unwrap();
        c.block(&s, 1).unwrap();
        c.stop(&s).unwrap();
        s.run(second[i].stop(&s)).unwrap();
    }
}

#[test]
fn one_alternate_translation_or_lost_endpoint_invalidates_the_route() {
    let s = Sim::new(Ports::default(), DMA_BASE);
    let block = Block::new(s.alloc(ROOT, 4096)).unwrap();
    let mut trees = [tree(&s), tree(&s)];
    let mut units =
        [0, 1].map(|i| Controller::new(Ports::registers(&s, i).unwrap().0, &block, Config::SYSTEM));
    let mut guards = [0, 1].map(|i| {
        s2::Controller::new(
            Ports::registers(&s, i).unwrap().1,
            &[],
            s2::Config::EMBEDDED,
        )
    });
    let mut rights = s2::Domain::<Buffer>::new(2, Granule::K64);
    for i in 0..2 {
        let c = &mut units[i];
        c.start(&s).unwrap();
        c.attach(&s, 1, &trees[i]).unwrap();
        let p = &mut guards[i];
        s.run(p.start(&s)).unwrap();
        s.run(p.attach(&s, 0, &rights)).unwrap();
        let base = ENTRY.pa + PAGE * i as u64;
        assert!(
            trees[i]
                .map(&s, ENTRY.iova, base, ENTRY.len, ENTRY.prot)
                .unwrap()
                .is_none()
        );
    }
    let f = rights
        .protect(
            ENTRY.pa & !(s2::wire::REGION - 1),
            s2::wire::REGION,
            Permission::Read,
        )
        .unwrap();
    s.run(s2::sync_group(&mut guards, &s, &f)).unwrap();
    rights.complete(f).unwrap();
    let capture = || Ports::dma_pages(&s, STREAMS, &[ENTRY]);
    assert!(
        matches!(capture(),Err(CaptureError::Walk(Fault::Address(1,BusAddr(addr)))) if addr==ENTRY.pa+PAGE)
    );
    s.with_device(|g, _| {
        assert_eq!(g.config(), [ModelConfig::default(); 2]);
        assert!(!g.inject(2, Injection::Disconnect));
        assert!(g.inject(1, Injection::Disconnect));
    });
    assert!(matches!(
        capture(),
        Err(CaptureError::Walk(Fault::Inactive(1)))
    ));
    s.with_device(|g, _| g.vanish());
    assert!(matches!(
        capture(),
        Err(CaptureError::Walk(Fault::Translation(
            0,
            WalkError::Inactive
        )))
    ));
    assert_eq!(s.mmio().read32(0), u32::MAX);
    assert!(Ports::registers(&s, 2).is_none());
    assert!(Group::<0>::dma_pages(&Sim::new(Group::default(), DMA_BASE), [], &[ENTRY]).is_err());
}
