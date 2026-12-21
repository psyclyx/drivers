//! Coherent xHCI pages shared with the AoC service.
mod common;
use aoc_usb::{
    Controller, Direction, Error, Invalid, Ring,
    memory::{Bank, Pools, Reservation, identity},
    wire::MAX_COMMAND,
};
use aoc_usb_model::{Model, ModelConfig};
use common::{DEVICE, RING, config};
use hw::{BusAddr, ByteSource, DmaBuffer, Segment, dma::HostDma};
use iommu::{
    Access, Prot,
    lease::{Lease, Mapping},
};
use proptest::prelude::*;
use sim::Sim;
use sysmmu_v9::{
    Block, Config, Controller as Smmu, Domain, Geometry,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::{Abort, Model as Translation, REQUEST, Request, STREAMS};
use xhci::{Dcbaa, Quirks, TRBS_PER_SEGMENT, TransferRing};

const PAGE: u32 = 4096;
const FAST: Mapping = identity(Segment::new(BusAddr(0x1000_0000), 3 * PAGE));
const SLOW: Mapping = identity(Segment::new(BusAddr(0x2000_0000), 5 * PAGE));
const EXTRA: Mapping = identity(Segment::new(BusAddr(0x3000_0000), 32 * PAGE));

#[test]
fn fallback_order_fragmentation_and_non_pool_region() {
    let plan = [FAST, SLOW, EXTRA];
    let mut bitmap = [u64::MAX; 2];
    let mut p = Pools::new(&plan, PAGE, &mut bitmap).unwrap();
    assert!(p.is_clear());
    let mut held = Vec::new();
    for expected in [FAST.iova, FAST.iova + 4096, FAST.iova + 8192] {
        let r = p.reserve(64).unwrap();
        assert_eq!(r.device(), Segment::new(BusAddr(expected), 64));
        assert_eq!(r.capacity(), 4096);
        held.push(r);
    }
    p.release(held.remove(1)).unwrap();
    let r = p.reserve(2 * 4096 + 1).unwrap();
    assert_eq!((r.bank(), r.offset(), r.capacity()), (Bank::Dram, 0, 16384));
    assert_eq!(
        p.reserve_ring(2).unwrap_err(),
        Error::Invalid(Invalid::Pages)
    );
    let free = p.reserve_ring(1).unwrap();
    assert_eq!((free.bank(), free.offset()), (Bank::Sram, PAGE));
    for token in held.into_iter().chain([free, r]) {
        p.release(token).unwrap();
    }
    assert!(p.is_clear());
    assert_eq!(bitmap, [0, u64::MAX]);
}

#[test]
fn high_aperture_and_wrong_owner() {
    let high = Mapping {
        iova: 1 << 32,
        ..FAST
    };
    let windows = [high, SLOW];
    let mut bits = [0];
    let mut p = Pools::new(&windows, PAGE, &mut bits).unwrap();
    let context = p.reserve(1024).unwrap();
    assert_eq!(context.bank(), Bank::Sram);
    let ring = p.reserve_ring(2).unwrap();
    assert_eq!(ring.bank(), Bank::Dram);
    let mut other = [0];
    let mut owner = Pools::new(&[FAST, SLOW], PAGE, &mut other).unwrap();
    let foreign = owner.reserve(1024).unwrap();
    let context = owner.release(context).unwrap_err();
    assert!(!owner.is_clear());
    owner.release(foreign).unwrap();
    p.release(context).unwrap();
    p.release(ring).unwrap();
    assert!(p.is_clear());
}

#[test]
fn large_order_crosses_words_but_not_banks() {
    let page = 16384;
    let plan = [
        Mapping {
            len: 130 * 16384,
            ..FAST
        },
        Mapping {
            len: 129 * 16384,
            ..SLOW
        },
    ];
    let mut words = [0; 5];
    let mut p = Pools::new(&plan, page, &mut words).unwrap();
    let first = p.reserve_ring(257).unwrap();
    assert_eq!(first.capacity(), 128 * page);
    assert_eq!(first.bank(), Bank::Sram);
    let next = p.reserve(128 * page as usize).unwrap();
    assert_eq!(next.bank(), Bank::Dram);
    assert_eq!(next.offset(), 0);
    let last = p.reserve(64).unwrap();
    assert_eq!(last.offset(), 128 * page);
    p.release(first).unwrap();
    let replacement = p.reserve_ring(257).unwrap();
    assert_eq!(replacement.offset(), 0);
    assert_eq!(replacement.bank(), Bank::Sram);
    p.release(last).unwrap();
    p.release(next).unwrap();
    p.release(replacement).unwrap();
    assert!(p.is_clear());
}

#[test]
fn validation_precedes_bitmap_or_buffer_modification() {
    let windows = [FAST, SLOW];
    for bad in [
        Mapping {
            pa: FAST.pa,
            ..SLOW
        },
        Mapping {
            iova: FAST.iova,
            ..SLOW
        },
        Mapping { pa: 3, ..SLOW },
        Mapping {
            prot: Prot::READ,
            ..SLOW
        },
        Mapping {
            prot: Prot::RW | Prot::MMIO,
            ..SLOW
        },
        Mapping {
            iova: u64::MAX - 4095,
            ..SLOW
        },
        Mapping { len: 0, ..SLOW },
    ] {
        let mut bits = [u64::MAX];
        assert!(Pools::new(&[FAST, bad], PAGE, &mut bits).is_err());
        assert_eq!(bits, [u64::MAX]);
    }
    assert!(Pools::words(&windows[..1], PAGE).is_err());
    assert!(Pools::words(&windows, 2048).is_err());
    assert!(Pools::new(&windows, PAGE, &mut []).is_err());
    let mut bits = [0];
    let mut p = Pools::new(&windows, PAGE, &mut bits).unwrap();
    assert!(p.reserve(0).is_err());
    assert!(p.reserve(usize::MAX).is_err());
    assert!(p.reserve_ring(0).is_err());
    assert!(p.reserve_ring(u32::MAX).is_err());
    let mut r = p.reserve(96).unwrap();
    let mut short = HostDma::new([0xa5; 95], BusAddr(FAST.pa));
    let mut wrong = HostDma::new([0xa5; 128], BusAddr(FAST.pa + 8));
    assert!(r.initialize(&mut short).is_err());
    assert!(r.initialize(&mut wrong).is_err());
    assert_eq!(wrong.bytes(), [0xa5; 128]);
    let mut good = HostDma::new([0xa5; 128], BusAddr(FAST.pa));
    assert_eq!(r.initialize(&mut good).unwrap().len(), 96);
    assert_eq!(good.bytes()[..96], [0; 96]);
    assert_eq!(good.bytes()[96..], [0xa5; 32]);
    p.release(r).unwrap();
}

fn window(mem: &impl DmaBuffer, iova: u64) -> Mapping {
    Mapping {
        iova,
        pa: mem.bus_addr().0,
        len: mem.len() as u64,
        prot: Prot::RW,
    }
}
fn query(address: u64) -> Request {
    Request {
        address,
        access: Access::Read,
        ..REQUEST
    }
}

#[test]
fn real_xhci_handoff_and_sysmmu_walks() {
    let s = Sim::new(Translation::default(), BusAddr(0x4_1000_0000));
    let b = Block::new(s.alloc(ROOT, 4096)).unwrap();
    let mut domain = Domain::<_, 2>::new(
        s.alloc(ROOT, 4096),
        s.alloc(2 * TABLE, 1024),
        Geometry::SYSTEM,
    )
    .unwrap();
    let mut mmu = Smmu::new(
        s.mmio(),
        &b,
        Config {
            vids: 2,
            streams: &STREAMS,
            ..Config::SYSTEM
        },
    );
    mmu.start(&s).unwrap();
    mmu.attach(&s, 2, &domain).unwrap();
    let mut sram = s.alloc(4096, 4096);
    let mut dram = s.alloc(16384, 4096);
    let extra = s.alloc(4096, 4096);
    let windows = [
        window(&sram, 0x1100_0000),
        window(&dram, 0x1101_0000),
        window(&extra, 0x1102_0000),
    ];
    let mut bits = [0];
    let mut pages = Pools::new(&windows, PAGE, &mut bits).unwrap();
    let mut lease = Lease::new(&domain, pages.mappings()).unwrap();
    s.run(lease.activate(&s, &mut domain, &mut mmu)).unwrap();
    let mut context = pages.reserve(2048).unwrap();
    let mut transfer = pages.reserve_ring(2).unwrap();
    assert_eq!(context.bank(), Bank::Sram);
    assert_eq!(transfer.bank(), Bank::Dram);
    {
        let dcbaa = Dcbaa::new(context.initialize(&mut sram).unwrap(), 255).unwrap();
        let ring = TransferRing::<_, 4>::new(
            transfer.initialize(&mut dram).unwrap(),
            TRBS_PER_SEGMENT,
            Quirks::NONE,
            0x110,
        )
        .unwrap();
        let first = ring.ring().addr_of(0);
        assert_eq!(first.0, windows[1].iova);
        let mut m = Model::new(ModelConfig::default());
        let mut scratch = [0; MAX_COMMAND];
        let mut usb = Controller::new(&mut m, &mut scratch, config());
        s.run(usb.start(&s, Some(dcbaa.bus_addr()))).unwrap();
        s.run(usb.notify(&s, DEVICE, true)).unwrap();
        s.run(usb.offload(&s, true)).unwrap();
        s.run(usb.ring(&s, Direction::Capture, Ring { first, ..RING }))
            .unwrap();
        s.with_device(|model, cx| {
            for w in windows {
                assert_eq!(model.translate(cx, query(w.iova)), Ok(w.pa));
            }
            let mut link = [0; 16];
            model
                .dma(cx, query(first.0 + 4096 - 16), &mut link)
                .unwrap();
            assert_eq!(link.u64_at(0), first.0 + 4096);
            model
                .dma(cx, query(first.0 + 8192 - 16), &mut link)
                .unwrap();
            assert_eq!(link.u64_at(0), first.0);
        });
        s.run(usb.notify(&s, DEVICE, false)).unwrap();
        s.run(usb.stop(&s)).unwrap();
        assert_eq!(&m.requests()[5][20..24], &(first.0 as u32).to_le_bytes());
    }
    pages.release(transfer).unwrap();
    pages.release(context).unwrap();
    assert!(pages.is_clear());
    s.run(lease.release(&s, &mut domain, &mut mmu)).unwrap();
    assert_eq!(
        s.with_device(|m, cx| m.translate(cx, query(windows[1].iova))),
        Err(Abort::Page)
    );
    mmu.stop(&s).unwrap();
}

proptest! {
    #[test]
    fn order_search_matches_exclusive_intervals(ops in prop::collection::vec((any::<u8>(),any::<bool>()),1..65)){
        let plan=[Mapping{len:67*4096,..FAST},Mapping{len:81*4096,..SLOW}];
        let mut bits=[0;3];
        let mut p=Pools::new(&plan,PAGE,&mut bits).unwrap();
        let mut held=Vec::<Reservation>::new();
        for (n,release) in ops {
            if release && !held.is_empty(){
                let r=held.swap_remove(usize::from(n)%held.len());
                p.release(r).unwrap();
            }else{
                let bytes=usize::from(n)*256+1;
                let size=bytes.max(4096).next_power_of_two() as u64;
                let expect=plan.iter().find_map(|region|(0..region.len/size).map(|i|region.iova+size*i).find(|&base|
                    held.iter().all(|other|{
                        let start=other.device().addr.0;
                        start>=base+size || start+u64::from(other.capacity())<=base
                    })));
                match p.reserve(bytes){
                    Ok(r)=>{
                        prop_assert_eq!(Some(r.device().addr.0),expect);
                        prop_assert_eq!(u64::from(r.capacity()),size);
                        held.push(r);
                    }
                    Err(e)=>{prop_assert_eq!(e,Error::Invalid(Invalid::Pages));prop_assert_eq!(expect,None);}
                }
            }
        }
        for r in held{p.release(r).unwrap();}
        prop_assert!(p.is_clear());
    }
}
