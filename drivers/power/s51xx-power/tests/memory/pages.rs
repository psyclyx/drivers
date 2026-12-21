//! Static CPIF windows and dynamic receive pages on a single domain.
use super::{CFG, FIRST, IPC, MSI, Mappings, Region, world};
use cpif::{
    Protocol,
    pktproc::{Address, Rx, Status},
};
use exynos_pktproc::{
    Config, Downlink, Region as Area, Regions,
    pages::{Change, Entry, Paged},
};
use exynos_pktproc_model::{Model, ModelConfig};
use hw::{BusAddr, DmaBuffer, Segment};
use iommu::Prot;
use probe::audit;
use sim::Sim;
use sysmmu_v9::Controller;
use sysmmu_v9_model::{Model as Mmu, REQUEST};

const BASE: BusAddr = BusAddr(FIRST + 0xc000);
const CONFIG: Config = Config {
    base: BASE.0,
    address: Address::Bits36,
    protocol: Protocol::Sit,
    extended: true,
    rx: Some(Downlink {
        slot: 2048,
        front: 192,
        exclusive: true,
        ..Downlink::sockets(
            Regions {
                info: Area::new(0, 128),
                descriptors: Area::new(128, 3968),
                buffers: Area::new(4096, 16384),
            },
            1,
            1600,
        )
    }),
    tx: None,
};

fn route(io: &Sim<Mmu>, s: &Sim<Model>, maps: &[Region]) {
    let entries: Vec<_> = maps.iter().copied().map(Into::into).collect();
    let pages = sysmmu_v9_model::dma_pages(
        io,
        REQUEST,
        &entries,
        |m| Some(BusAddr(m.iova)),
        |a| Some(a.0),
    )
    .unwrap();
    s.with_bus(|bus| pages.install(bus));
}

#[test]
fn posted_pages_on_the_active_cpif_domain() {
    let (io, b, mut tables) = world();
    let mut mmu = Controller::new(io.mmio(), &b, CFG);
    mmu.start(&io).unwrap();
    mmu.attach(&io, 2, &tables).unwrap();
    let mut cfg = CONFIG;
    cfg.rx = Some(cfg.rx.unwrap().for_pages(4096, 192, 256, 4096).unwrap());
    let s = Sim::new(
        Model::new(ModelConfig::for_window(cfg, BASE).unwrap()),
        BusAddr(0x6_3010_0000),
    );
    let mem = s.alloc(4096, 4096);
    let page = s.alloc(4096, 4096);
    page.sync_for_device(0, page.len());
    let ranges = [
        IPC,
        MSI,
        Region {
            physical: mem.bus_addr().0,
            ..Region::identity(BASE.0, 20480).prefix(4096).unwrap()
        },
    ];
    let mut static_maps = Mappings::new(&mut tables, &ranges).unwrap();
    io.run(static_maps.install(&io, &mut mmu)).unwrap();
    {
        let mut table = [Entry::EMPTY; 4];
        let mem = static_maps.remap(2, mem).ok().unwrap();
        let mut rx = Paged::new(
            mem,
            static_maps.active_domain().unwrap(),
            Prot::WRITE,
            &mut table,
            cfg,
        )
        .unwrap();
        rx.prepare(&s).unwrap();
        let mapping = rx.post(&s, 0, Segment::new(page.bus_addr(), 4096)).unwrap();
        assert_eq!(
            io.run(rx.flush(&io, &mut mmu)),
            Ok(Some(Change::Post(mapping)))
        );
        let posted = Region {
            iova: mapping.device.addr.0,
            physical: page.bus_addr().0,
            bytes: 4096,
            permissions: Prot::WRITE,
        };
        route(&io, &s, &[ranges[2], posted]);
        assert!(s.with_bus(|bus| bus.try_read(mapping.device.addr, &mut [0]).is_err()));
        rx.arm(&s).unwrap();
        s.with_device(Model::negotiate).unwrap();
        rx.start(&s).unwrap();

        let descriptor = Rx {
            channel: 184,
            status: Status::DONE,
            ..Rx::default()
        };
        let body = b"one active domain";
        s.with_device(|peer, cx| peer.deliver(cx, 0, descriptor, body))
            .unwrap();
        assert_eq!(
            rx.receive(&s, 0, |frame| {
                assert_eq!(frame.mapping, mapping);
                let offset = (frame.payload.addr.0 - page.bus_addr().0) as usize;
                let mut data = [0; 17];
                page.sync_for_cpu(offset, data.len());
                page.read_bytes(offset, &mut data);
                Ok(data)
            })
            .unwrap(),
            Some(*body)
        );
        assert_eq!(rx.retire(0).unwrap(), None);
        rx.stop(&s);
        assert_eq!(rx.retire(0).unwrap(), Some(mapping));
        assert_eq!(
            io.run(rx.flush(&io, &mut mmu)),
            Ok(Some(Change::Retire(mapping)))
        );
        assert!(rx.released());
        route(&io, &s, &[ranges[2]]);
        assert!(s.with_bus(|bus| bus.try_write(mapping.device.addr, &[1]).is_err()));
    }
    assert_eq!(static_maps.translate(BASE.offset(4096).0), None);
    assert_eq!(static_maps.translate(BASE.0), Some(ranges[2].physical));
    assert_eq!(
        io.with_device(|mmu, cx| mmu.translate(cx, REQUEST)),
        Ok(IPC.physical + 0x31)
    );
    io.run(static_maps.revoke(&io, &mut mmu)).unwrap();
    assert!(static_maps.released());
    route(&io, &s, &[]);
    assert!(s.with_bus(|bus| bus.try_read(BASE, &mut [0]).is_err()));
    let trace = s.records();
    assert_eq!(audit::sync(&trace, &[]).next(), None);
    assert_eq!(audit::fences(&trace, &[]).next(), None);
    assert_eq!(tables.free_pages(), 2);
    mmu.stop(&io).unwrap();
}
