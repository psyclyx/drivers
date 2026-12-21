//! Mirror the coherent USB aperture on an independent SysMMU v9 model.
//! Existing HCD allocations use identity addresses. The event ring, ERST
//! and PCM payload use distinct nonidentity addresses on that same stream.
use aoc_usb::memory::{Bank, Pools, identity};
use hw::{
    BusAddr, DmaBuffer, Segment,
    dma::{Remap, View},
};
use iommu::lease::{Lease, Mapping};
use sim::{DMA_BASE, DmaFault, Sim, SimDma};
use sysmmu_v9::{
    Block, Config, Controller, Domain, Geometry,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::{Abort, Model, REQUEST, Request, STREAMS, dma_pages};
use xhci_model::XhciModel;

const PAGE: usize = 4096;
type Buffer<'a> = Remap<View<'a, SimDma<XhciModel>>>;
fn window(data: &impl DmaBuffer, iova: u64) -> Mapping {
    Mapping {
        iova,
        ..identity(Segment::new(
            data.bus_addr(),
            u32::try_from(data.len()).unwrap(),
        ))
    }
}

/// Run with the xHCI controller active. Stop USB and AoC DMA before
/// returning, so no descriptor or sample can outlive its translation.
pub(super) fn with_active(
    x: &Sim<XhciModel>,
    run: impl FnOnce(Buffer<'_>, Buffer<'_>, Buffer<'_>),
) {
    let s = Sim::new(Model::default(), BusAddr(0x4_1000_0000));
    let block = Block::new(s.alloc(ROOT, PAGE as u64)).unwrap();
    let mut domain = Domain::<_, 2>::new(
        s.alloc(ROOT, PAGE as u64),
        s.alloc(2 * TABLE, 1024),
        Geometry::SYSTEM,
    )
    .unwrap();
    let mut mmu = Controller::new(
        s.mmio(),
        &block,
        Config {
            vids: 1 << REQUEST.vid,
            streams: &STREAMS,
            ..Config::SYSTEM
        },
    );
    mmu.start(&s).unwrap();
    mmu.attach(&s, 1 << REQUEST.vid, &domain).unwrap();

    let mut sram = x.alloc(PAGE, PAGE as u64);
    let mut dram = x.alloc(PAGE, PAGE as u64);
    let mut audio = x.alloc(2 * PAGE, PAGE as u64);
    let prior = u32::try_from(sram.bus_addr().0 - DMA_BASE.0).unwrap();
    let mappings = [
        window(&sram, 0x1100_0000),
        window(&dram, 0x1100_1000),
        window(&audio, 0x1100_2000),
        identity(Segment::new(DMA_BASE, prior)),
    ];
    let mut bits = [0];
    let mut pool = Pools::new(&mappings, PAGE as u32, &mut bits).unwrap();
    let mut lease = Lease::new(&domain, pool.mappings()).unwrap();
    s.run(lease.activate(&s, &mut domain, &mut mmu)).unwrap();
    let pages = dma_pages(
        &s,
        REQUEST,
        lease.mappings(),
        |m| Some(BusAddr(m.iova)),
        |a| Some(a.0),
    )
    .unwrap();
    x.with_bus(|bus| {
        pages.install(bus);
        // A device using the old physical address must fail.
        let raw = sram.bus_addr();
        assert_eq!(bus.try_read(raw, &mut [0]), Err(DmaFault::Rejected(raw)));
    });

    let mut table = pool.reserve(64).unwrap();
    let mut events = pool.reserve(PAGE).unwrap();
    assert_eq!((table.bank(), events.bank()), (Bank::Sram, Bank::Dram));
    // The capture packet straddles the two PCM pages.
    let offset = PAGE - 32;
    let payload = Remap::new(
        View::new(&mut audio, offset, 512).unwrap(),
        BusAddr(mappings[2].iova + offset as u64),
    )
    .unwrap_or_else(|_| panic!("aligned payload mapping rejected"));
    run(
        events.initialize(&mut dram).unwrap(),
        table.initialize(&mut sram).unwrap(),
        payload,
    );
    x.with_bus(sim::Bus::clear_dma_route);
    pool.release(events).unwrap();
    pool.release(table).unwrap();
    assert!(pool.is_clear());
    s.run(lease.release(&s, &mut domain, &mut mmu)).unwrap();
    for map in mappings {
        for address in [map.iova, map.iova + map.len - 1] {
            let probe = Request { address, ..REQUEST };
            assert_eq!(
                s.with_device(|m, cx| m.translate(cx, probe)),
                Err(Abort::Page)
            );
        }
    }
    mmu.stop(&s).unwrap();
}
