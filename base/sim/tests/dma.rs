//! Device-side translation must preserve direct physical host access.
use hw::{Segment, dma::Remap};
use sim::{Bus, BusAddr, Ctx, DMA_BASE, DmaAccess, DmaBuffer, DmaFault, FlatRegs, Sim};

#[test]
fn map_discontiguous_pages_and_keep_trace_physical() {
    fn assert_compatible<T: Send + Sync>() {}
    assert_compatible::<Bus>();
    assert_compatible::<Ctx>();
    let sim = Sim::new(FlatRegs::new(32), DMA_BASE);
    let low = sim.alloc(4096, 4096);
    let high = sim.alloc(4096, 4096);
    let mut first = Remap::new(high, BusAddr(0x4000)).ok().unwrap();
    let mut second = Remap::new(low, BusAddr(0x5000)).ok().unwrap();
    let backing = [first.original(), second.original()];
    sim.with_bus(|bus| {
        bus.set_dma_route(move |req, _| {
            let index = (req.addr.0 >> 12).checked_sub(4)?;
            let off = req.addr.0 & 4095;
            Some(Segment::new(
                backing.get(usize::try_from(index).ok()?)?.offset(off),
                req.len.min(4096 - off as u32),
            ))
        });
    });
    first.write_u32_le(4092, 0x0123_4567);
    first.sync_for_device(4092, 4);
    second.write_u32_le(0, 0x89ab_cdef);
    second.sync_for_device(0, 4);
    sim.with_device(|_, cx| {
        assert_eq!(cx.read_u64_le(BusAddr(0x4ffc)), 0x89ab_cdef_0123_4567);
        cx.write_u64_le(BusAddr(0x4ffc), 0x3210_7654_ba98_fedc);
        assert_eq!(
            cx.try_write(backing[0], &[0]),
            Err(DmaFault::Rejected(backing[0]))
        );
        assert_eq!(&cx.region(backing[1])[..4], &0x3210_7654u32.to_le_bytes());
    });
    first.sync_for_cpu(4092, 4);
    second.sync_for_cpu(0, 4);
    assert_eq!(first.read_u32_le(4092), 0xba98_fedc);
    assert_eq!(second.read_u32_le(0), 0x3210_7654);
    let trace: Vec<_> = sim
        .records()
        .iter()
        .filter_map(|r| r.record.dma().map(probe::Dma::addr))
        .collect();
    assert_eq!(
        trace,
        [
            backing[0].0 + 4092,
            backing[0].0 + 4092,
            backing[1].0,
            backing[1].0,
            backing[0].0 + 4092,
            backing[1].0,
            backing[0].0 + 4092,
            backing[1].0
        ]
    );
    sim.with_bus(|bus| {
        bus.clear_dma_route();
        assert_eq!(bus.read_u32_le(backing[1]), 0x3210_7654);
    });
}

#[test]
fn late_faults_are_atomic_and_directional() {
    let mut bus = Bus::new(DMA_BASE);
    let phys = bus.alloc(8, 8);
    let start = BusAddr(0x8000);
    bus.write(phys, &[5; 8]);
    bus.set_dma_route(move |req, dir| {
        if req.addr == start {
            return Some(Segment::new(phys, 4));
        }
        (dir == DmaAccess::Read).then(|| Segment::new(phys.offset(6), 4))
    });
    let mut dst = [7; 8];
    assert_eq!(
        bus.try_read(start, &mut dst),
        Err(DmaFault::Unmapped(phys.offset(6)))
    );
    assert_eq!(dst, [7; 8]);
    assert_eq!(
        bus.try_write(start, &[1; 8]),
        Err(DmaFault::Rejected(start.offset(4)))
    );
    assert_eq!(bus.region(phys), [5; 8]);
    bus.try_write(start, &[]).unwrap();
}

#[test]
fn malformed_mappings_never_reach_memory() {
    let mut bus = Bus::new(DMA_BASE);
    let phys = bus.alloc(8, 8);
    let end = BusAddr(u64::MAX);
    assert_eq!(bus.try_write(end, &[1; 2]), Err(DmaFault::Overflow(end)));
    assert_eq!(
        bus.try_write(phys.offset(8), &[1]),
        Err(DmaFault::Unmapped(phys.offset(8)))
    );
    for invalid in [
        Segment::new(phys, 0),
        Segment::new(phys, 5),
        Segment::new(end, 4),
    ] {
        bus.set_dma_route(move |_, _| Some(invalid));
        assert_eq!(bus.try_write(phys, &[2; 4]), Err(DmaFault::Invalid(phys)));
    }
    assert_eq!(bus.region(phys), [0; 8]);
}

#[test]
fn snapshots_reject_partial_pages_and_duplicate_permissions_atomically() {
    use sim::{
        DmaAccess::{Read, Write},
        DmaPages,
    };
    assert!(DmaPages::new(0).is_none());
    assert!(DmaPages::new(96).is_none());
    let mut pages = DmaPages::new(4096).unwrap();
    let mut bus = Bus::new(DMA_BASE);
    let a = bus.alloc(4096, 4096);
    let b = bus.alloc(4096, 4096);
    let start = BusAddr(0x9_0000_0000);
    let second = start.offset(4096);
    let all = Segment::new(start, 8192);
    let left = Segment::new(start, 4096);
    let right = Segment::new(second, 4096);
    let walk = |addr: BusAddr| Some(a.offset(addr.0 - start.0));
    assert_eq!(
        pages.capture(Segment::new(start, 7), Read, walk),
        Err(DmaFault::Invalid(start))
    );
    assert_eq!(
        pages.capture(all, Read, |addr| if addr == second {
            None
        } else {
            walk(addr)
        }),
        Err(DmaFault::Rejected(second))
    );
    assert_eq!(pages.lookup(left, Read), None);
    assert_eq!(
        pages.capture(left, Read, |_| Some(a)),
        Err(DmaFault::Invalid(start))
    );
    pages.capture(right, Read, walk).unwrap();
    assert_eq!(
        pages.capture(all, Read, walk),
        Err(DmaFault::Invalid(second))
    );
    assert_eq!(pages.lookup(left, Read), None);
    pages.capture(left, Read, walk).unwrap();
    pages.capture(left, Write, walk).unwrap();
    let crossing = start.offset(4094);
    pages.install(&mut bus);
    bus.write_u32_le(start, 575);
    assert_eq!(bus.read_u32_le(start), 575);
    assert_eq!(
        bus.try_write(crossing, &[1, 2, 3]),
        Err(DmaFault::Rejected(second))
    );
    bus.region_mut(b)[0] = 5;
    assert_eq!(bus.read_u32_le(crossing), 5 << 16);
}

#[test]
fn no_route_means_exactly_one_allocation() {
    let mut bus = Bus::new(DMA_BASE);
    let first = bus.alloc(4, 4);
    let next = bus.alloc(4, 4);
    assert_eq!(next, first.offset(4));
    let mut dst = [9; 8];
    assert_eq!(
        bus.try_write(first, &[4; 8]),
        Err(DmaFault::Unmapped(first))
    );
    assert_eq!(
        bus.try_read(first, &mut dst),
        Err(DmaFault::Unmapped(first))
    );
    assert_eq!(dst, [9; 8]);
    assert_eq!(bus.region(first), [0; 4]);
    assert_eq!(bus.region(next), [0; 4]);
    bus.set_dma_route(|req, _| Some(Segment::new(req.addr, req.len.min(4))));
    bus.try_write(first, &[5; 8]).unwrap();
    bus.try_read(first, &mut dst).unwrap();
    assert_eq!(dst, [5; 8]);
}
