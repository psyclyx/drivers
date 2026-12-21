//! Dynamic packet pages, real PCIe SysMMU domain and invalidations.
mod common;
use common::{World, config, descriptor, tcp};
use cpif::pktproc::{FORE, Lro, Rx};
use exynos_pktproc::{
    Config, Downlink, Error, Fault, Invalid, Region, Regions, Splitter, State,
    pages::{Change, Entry, Frame, Mapping, Paged, Storage},
};
use exynos_pktproc_model::{Error as PeerError, Fault as Inject, Model, ModelConfig};
use hw::{
    BusAddr, DmaBuffer, Hal, Kind, NopHal, Segment, dma::HostDma, testing::assert_send, time::us,
};
use iommu::{Access, Invalidate, Prot};
use probe::audit;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use sysmmu_v9::{
    Block, Config as MmCfg, Controller, Domain, Flush, Geometry, Mode,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::{Model as Mmu, REQUEST, Request, STREAMS};

type Tables = Domain<SimDma<Mmu>, 2>;
type Buffer = SimDma<Model>;
type Engine<'a> = Paged<'a, Buffer, Tables>;
type Unit<'a> = Controller<'a, SimMmio<Mmu>, SimDma<Mmu>>;
const BASE: BusAddr = BusAddr(0x4_8010_0000);
const IO: MmCfg<'static> = MmCfg {
    vids: 2,
    mode: Mode::Pcie,
    streams: &STREAMS,
    ..MmCfg::SYSTEM
};
fn profile() -> Config {
    let r = Regions {
        info: Region::new(0, 128),
        descriptors: Region::new(128, 3968),
        buffers: Region::new(4096, 32768),
    };
    Config {
        rx: Some(Downlink {
            slot: 2048,
            front: 192,
            exclusive: true,
            ..Downlink::sockets(r, 2, 1600)
        }),
        tx: None,
        ..config()
    }
}
fn exercise(
    geometry: Geometry,
    run: impl FnOnce(&World, &Sim<Mmu>, &mut Engine<'_>, &mut Unit<'_>),
) {
    let s = Sim::new(
        Model::new(ModelConfig::for_window(profile(), BASE).unwrap()),
        BASE,
    );
    let unit = Sim::new(Mmu::default(), DMA_BASE);
    let b = Block::new(unit.alloc(ROOT, 4096)).unwrap();
    let mut tables = Tables::new(
        unit.alloc(ROOT, 4096),
        unit.alloc(TABLE * 2, 1024),
        geometry,
    )
    .unwrap();
    let cfg = if geometry.invalidate_map {
        IO
    } else {
        MmCfg {
            mode: Mode::System,
            ..IO
        }
    };
    let mut iommu = Controller::new(unit.mmio(), &b, cfg);
    iommu.start(&unit).unwrap();
    iommu.attach(&unit, 2, &tables).unwrap();
    let mut table = [Entry::EMPTY; 8];
    let mem = s.alloc(4096, 4096);
    let _gap = s.alloc(65536, 4096);
    let mut c = Paged::new(mem, &mut tables, Prot::WRITE, &mut table, profile()).unwrap();
    assert_eq!(c.storage().entries(), 8);
    c.prepare(&s).unwrap();
    run(&s, &unit, &mut c, &mut iommu);
    c.stop(&s);
    unit.run(c.flush(&unit, &mut iommu)).unwrap();
    for queue in 0..2 {
        while let Some(m) = c.retire(queue).unwrap() {
            assert_eq!(
                unit.run(c.flush(&unit, &mut iommu)),
                Ok(Some(Change::Retire(m)))
            );
        }
    }
    assert!(c.released());
    assert_eq!(c.into_buffer().len(), 4096);
    assert_eq!(tables.free_pages(), 2);
    iommu.stop(&unit).unwrap();
    let trace = s.records();
    assert_eq!(audit::sync(&trace, &[]).next(), None);
    assert_eq!(audit::fences(&trace, &[]).next(), None);
}
fn segment(bytes: &Buffer) -> Segment {
    bytes.sync_for_device(0, bytes.len());
    Segment::new(bytes.bus_addr(), bytes.len() as u32)
}
fn copy(bytes: &Buffer, frame: Frame) -> Vec<u8> {
    assert_eq!(frame.mapping.backing.addr, bytes.bus_addr());
    let off = (frame.payload.addr.0 - bytes.bus_addr().0) as usize;
    let mut dst = vec![0; frame.payload.len as usize];
    bytes.sync_for_cpu(off, dst.len());
    bytes.read_bytes(off, &mut dst);
    dst
}
fn deliver(s: &World, io: &Sim<Mmu>, q: u8, rx: Rx, body: &[u8]) -> Result<(), PeerError> {
    s.with_device(|m, cx| {
        m.deliver_mapped(cx, q, rx, body, |page| {
            let r = Request {
                address: page.addr.0,
                access: Access::Write,
                ..REQUEST
            };
            io.with_device(|m, cx| m.translate(cx, r)).ok().map(BusAddr)
        })
    })
}
fn activate(s: &World, c: &mut Engine<'_>) {
    c.arm(s).unwrap();
    s.with_device(Model::negotiate).unwrap();
    c.start(s).unwrap();
    assert_eq!(c.state(), State::Running);
}
fn post(
    s: &World,
    io: &Sim<Mmu>,
    c: &mut Engine<'_>,
    mmu: &mut Unit<'_>,
    q: u8,
    buffer: &Buffer,
) -> Mapping {
    let mapping = c.post(s, q, segment(buffer)).unwrap();
    assert_eq!(c.translate(mapping.device.addr), Some(buffer.bus_addr()));
    assert_eq!(c.pending().unwrap().0, Change::Post(mapping));
    assert_eq!(io.run(c.flush(io, mmu)), Ok(Some(Change::Post(mapping))));
    mapping
}
#[test]
fn two_queues_variable_pages_slot_release_and_wrap() {
    exercise(Geometry::PCIE, |s, io, c, mmu| {
        let large = s.alloc(8192, 4096);
        let small = s.alloc(4096, 4096);
        let separate = s.alloc(4096, 4096);
        assert_eq!(c.space(0).unwrap(), Segment::new(BASE.offset(4096), 12288));
        let one = post(s, io, c, mmu, 0, &large);
        assert_eq!(c.arm(s), Err(Invalid::State.into()));
        let two = post(s, io, c, mmu, 0, &small);
        assert!(c.space(0).unwrap().is_empty());
        let other = post(s, io, c, mmu, 1, &separate);
        activate(s, c);
        deliver(s, io, 1, descriptor(), b"second").unwrap();
        let words = [1, 2].map(|data| hw::MsiMsg {
            address: 4096,
            data,
        });
        let irq = c.irq_handle(&words).unwrap().take_irq(words[1]).unwrap();
        assert_eq!(c.on_irq(s, irq), Ok(2));
        assert_eq!(c.peek(s, 1).unwrap().unwrap().mapping, other);
        let packets: [&[u8]; 6] = [b"alpha", b"bravo", b"gamma", b"delta", b"epsilon", b"zulu"];
        for bytes in packets {
            deliver(s, io, 0, descriptor(), bytes).unwrap();
        }
        assert_eq!(
            deliver(s, io, 0, descriptor(), b"full"),
            Err(PeerError::Full)
        );
        for (i, bytes) in packets.iter().enumerate() {
            let f = c.peek(s, 0).unwrap().unwrap();
            assert_eq!(f.slot, i as u32);
            assert_eq!(f.mapping, if i < 4 { one } else { two });
            assert_eq!(c.retire(0), Ok(None));
            let got = c
                .receive(s, 0, |v| Ok(copy(if i < 4 { &large } else { &small }, v)))
                .unwrap()
                .unwrap();
            assert_eq!(&got, *bytes);
            if i == 3 || i == 5 {
                assert_eq!(c.retire(0), Ok(Some(f.mapping)));
                assert_eq!(c.translate(f.mapping.device.addr), None);
                assert_eq!(c.space(0), Err(Invalid::Pending.into()));
                assert_eq!(
                    io.run(c.flush(io, mmu)),
                    Ok(Some(Change::Retire(f.mapping)))
                );
            }
        }
        assert_eq!(c.available(s, 0), Ok(0));
        assert_eq!(c.space(0).unwrap().len, 4096);
        let tail = post(s, io, c, mmu, 0, &small);
        assert_eq!(tail.first, 6);
        let head = post(s, io, c, mmu, 0, &large);
        assert_eq!(head, one);
        for n in 0..3 {
            deliver(s, io, 0, descriptor(), &[n; 80]).unwrap();
            let f = c.receive(s, 0, Ok).unwrap().unwrap();
            assert_eq!(f.slot, (u32::from(n) + 6) % 8);
            assert_eq!(copy(if n < 2 { &small } else { &large }, f), [n; 80]);
        }
        assert_eq!(
            copy(&separate, c.receive(s, 1, Ok).unwrap().unwrap()),
            b"second"
        );
    });
}

struct Pause(Kind);
impl Invalidate<Flush> for Pause {
    type Error = Kind;
    async fn invalidate<H: Hal + ?Sized>(&mut self, _: &H, _: &Flush) -> Result<(), Kind> {
        if self.0 == Kind::Timeout {
            core::future::pending().await
        } else {
            Err(self.0)
        }
    }
}
#[test]
fn cancelled_post_and_unmap_preserve_exact_record() {
    exercise(Geometry::PCIE, |s, io, c, mmu| {
        let a = s.alloc(8192, 4096);
        let page = c.post(s, 1, segment(&a)).unwrap();
        assert_eq!(
            io.run_within(us(4), c.flush(io, &mut Pause(Kind::Timeout))),
            None
        );
        assert_eq!(c.pending().unwrap().0, Change::Post(page));
        assert_eq!(c.arm(s), Err(Invalid::Pending.into()));
        assert_eq!(c.retire(0), Err(Invalid::Pending.into()));
        assert_eq!(
            io.run(c.flush(io, &mut Pause(Kind::Device))),
            Err(Fault::Invalidate(Kind::Device).into())
        );
        let fore = || s.with_device(|_, cx| cx.read_u32_le(BASE.offset(24 + FORE as u64)));
        assert_eq!(fore(), 0);
        c.stop(s);
        assert_eq!(c.prepare(s), Err(Invalid::Pending.into()));
        assert_eq!(io.run(c.flush(io, mmu)), Ok(Some(Change::Post(page))));
        assert_eq!(fore(), 0);
        assert_eq!(c.retire(1), Ok(Some(page)));
        assert_eq!(
            io.run(c.flush(io, &mut Pause(Kind::Gone))),
            Err(Error::Gone)
        );
        assert!(!c.released());
        let (request, fl) = c.pending().unwrap();
        io.run(mmu.invalidate(io, fl)).unwrap();
        assert_eq!(c.applied(io), Ok(request));
        assert_eq!(c.applied(io), Err(Invalid::State.into()));
        assert!(c.released());
        c.prepare(s).unwrap();
    });
}
#[test]
fn corrupt_return_never_selects_foreign_page() {
    exercise(Geometry::PCIE, |s, io, c, mmu| {
        let a = s.alloc(8192, 4096);
        let b = s.alloc(8192, 4096);
        post(s, io, c, mmu, 0, &a);
        post(s, io, c, mmu, 1, &b);
        activate(s, c);
        for fault in [
            Inject::Address(profile().base + 4096 + 16384 + 192),
            Inject::Reserved,
            Inject::Length(1601),
            Inject::Channel(0),
        ] {
            s.with_device(|m, _| m.inject(fault));
            deliver(s, io, 0, descriptor(), b"corrupt").unwrap();
            assert!(matches!(c.peek(s, 0), Err(Error::Device(_))));
            assert_eq!(c.available(s, 0), Ok(1));
            assert_eq!(c.discard(s, 0), Ok(true));
        }
        assert_eq!(c.discard(s, 0), Ok(false));
        assert!(c.retire(0).unwrap().is_some());
        io.run(c.flush(io, mmu)).unwrap();
        c.stop(s);
        assert_eq!(c.prepare(s), Err(Invalid::Pending.into()));
    });
}
#[test]
fn individual_packets_from_paged_tcp_aggregate() {
    exercise(Geometry::PCIE, |s, io, c, mmu| {
        let a = s.alloc(4096, 4096);
        let b = s.alloc(4096, 4096);
        post(s, io, c, mmu, 0, &a);
        post(s, io, c, mmu, 1, &b);
        activate(s, c);
        let head = tcp(0x19, b"prototype");
        deliver(
            s,
            io,
            0,
            Rx {
                lro: Lro::ON | Lro::FIRST,
                ..descriptor()
            },
            &head,
        )
        .unwrap();
        deliver(
            s,
            io,
            0,
            Rx {
                lro: Lro::LAST,
                ..descriptor()
            },
            b"sequence",
        )
        .unwrap();
        let mut header = [0; 64];
        let mut split = Splitter::new(&mut header);
        let mut dst = [0; 128];
        for part in [&head[40..], b"sequence"] {
            let f = c.peek(s, 0).unwrap().unwrap();
            let raw = copy(&a, f);
            assert_eq!(
                f.copy(&raw[1..], None, &mut dst),
                Err(Invalid::Length(raw.len() - 1).into())
            );
            assert!(
                c.receive(s, 0, |v| v.copy(&raw[..], Some(&mut split), &mut []))
                    .is_err()
            );
            let n = c
                .receive(s, 0, |v| v.copy(&raw[..], Some(&mut split), &mut dst))
                .unwrap()
                .unwrap();
            assert_eq!(&dst[40..n], part);
        }
        assert!(!split.pending());
    });
}
#[test]
fn no_flush_until_retirement_on_non_caching_map() {
    exercise(Geometry::SYSTEM, |s, io, c, _| {
        let a = s.alloc(4096, 4096);
        let b = s.alloc(4096, 4096);
        let x = c.post(s, 0, segment(&a)).unwrap();
        c.post(s, 1, segment(&b)).unwrap();
        assert!(c.pending().is_none());
        activate(s, c);
        deliver(s, io, 0, descriptor(), b"first").unwrap();
        deliver(s, io, 0, descriptor(), b"last").unwrap();
        for _ in 0..2 {
            assert_eq!(c.receive(s, 0, Ok).unwrap().unwrap().mapping, x);
        }
        assert_eq!(c.retire(0).unwrap(), Some(x));
        assert!(!c.released());
    });
}
#[test]
fn bad_physical_ranges_and_geometry_before_publication() {
    exercise(Geometry::PCIE, |s, _, c, _| {
        for (addr, n) in [
            (0, 0),
            (1, 4096),
            (u64::MAX - 4095, 4096),
            (0, 1024),
            (0, 16384),
        ] {
            assert_eq!(
                c.post(s, 0, Segment::new(BusAddr(addr), n)),
                Err(Invalid::Page.into())
            );
        }
        assert!(matches!(
            c.post(s, 0, Segment::new(BusAddr(1 << 36), 4096)),
            Err(Error::Device(Fault::Mapping(_)))
        ));
        assert_eq!(c.space(2), Err(Invalid::Queue(2).into()));
        assert!(c.released());
    });
    for granule in [0, 3072, 65536, 1 << 32] {
        assert!(Storage::new(profile(), granule).is_err());
    }
    for mutate in [
        (|d: &mut Downlink| d.slot = 2304) as fn(&mut Downlink),
        |d| d.reserve = 7,
        |d| d.regions.buffers.len -= 1,
        |d| d.regions.buffers.offset += 16,
        |d| d.regions.descriptors.offset = 0x10000,
    ] {
        let mut cfg = profile();
        mutate(cfg.rx.as_mut().unwrap());
        assert!(Storage::new(cfg, 4096).is_err());
    }
    let cfg = config();
    let (off, tx) = cfg.uplink_window().unwrap();
    assert_eq!((off, tx.base), (5120, cfg.base + 5120));
    assert_eq!(tx.layout().unwrap().tx(0).unwrap().buffers, 1280);
    assert_eq!(tx.layout().unwrap().bytes(), 9472);
    assert_eq!(profile().uplink_window(), Err(Invalid::Layout.into()));
}
type Local = HostDma<Vec<u8>>;
fn mem(len: usize, base: u64) -> Local {
    HostDma::new(vec![0; len], BusAddr(base))
}
#[test]
fn storage_limits_and_send() {
    let mut d = Domain::<_, 2>::new(
        mem(ROOT, 0x1000_0000),
        mem(TABLE * 2, 0x1100_0000),
        Geometry::PCIE,
    )
    .unwrap();
    let mut e = [Entry::EMPTY; 8];
    assert!(Paged::new(mem(4096, 0), &mut d, Prot::READ, &mut e, profile()).is_err());
    assert!(Paged::new(mem(4096, 0), &mut d, Prot::RW, &mut e[..7], profile()).is_err());
    assert!(Paged::new(mem(2048, 0), &mut d, Prot::RW, &mut e, profile()).is_err());
    assert!(Paged::new(mem(4096, 4), &mut d, Prot::RW, &mut e, profile()).is_err());
    assert!(Paged::new(mem(4096, 1 << 36), &mut d, Prot::RW, &mut e, profile()).is_err());
    let mut c = Paged::new(mem(4096, 0), &mut d, Prot::RW, &mut e, profile()).unwrap();
    let mut inv = Pause(Kind::Device);
    let future = c.flush(&NopHal, &mut inv);
    assert_send(&future);
    println!("flush {}", size_of_val(&future));
}
#[test]
fn size_from_host_padding_and_fragment_reserve() {
    let mut cfg = profile();
    let mut rx = cfg.rx.unwrap();
    rx.regions.buffers.len += 8100;
    let sized = rx.for_pages(4096, 192, 256, 8192).unwrap();
    assert_eq!((sized.slot, sized.reserve, sized.front), (2048, 5, 192));
    assert_eq!(sized.regions.buffers.len, 32768);
    cfg.rx = Some(sized);
    assert_eq!(Storage::new(cfg, 4096).unwrap().entries(), 8);
    assert_eq!(rx.for_pages(4096, 192, 257, 0).unwrap().slot, 4096);
    assert_eq!(
        rx.for_pages(4096, 192, 257, 16384),
        Err(Invalid::Page.into())
    );
    for granule in [0, 3072, 1 << 32] {
        assert_eq!(
            rx.for_pages(granule, 192, 256, 0),
            Err(Invalid::Page.into())
        );
    }
    rx.max_packet = 1;
    assert_eq!(
        rx.for_pages(4096, 0, 0, u32::MAX),
        Err(Invalid::Page.into())
    );
    rx.queues = 0;
    assert_eq!(rx.for_pages(4096, 0, 0, 0), Err(Invalid::Page.into()));
}

proptest! {
    #[test]
    fn rounded_whole_posts(queues in 0u8..7,front in any::<u16>(),tail in any::<u16>(),n in any::<u16>(),bytes in any::<u32>(),cache in any::<u16>(),log in 0u32..33) {
        let mut rx=profile().rx.unwrap();
        rx.queues=queues;
        rx.max_packet=n;
        rx.regions.buffers.len=bytes;
        rx.regions.buffers.offset=0;
        let page=1u64<<log;
        if let Ok(d)=rx.for_pages(page,front,tail,u32::from(cache)){
            let cap=d.regions.buffers.len/u32::from(queues);
            prop_assert!(d.slot.is_power_of_two());
            prop_assert_eq!(d.slot,(u32::from(n)+u32::from(front)+u32::from(tail)).next_power_of_two());
            prop_assert!(u64::from(cap).is_multiple_of(page));
            prop_assert!(cap.is_multiple_of(d.slot));
            prop_assert!(bytes-d.regions.buffers.len < u32::from(queues).saturating_mul(d.slot.max(page as u32)));
            prop_assert_eq!(d.reserve,1+u32::from(cache)/d.slot);
            prop_assert!((cap/d.slot-d.reserve)*d.slot>=d.slot.max(page as u32));
        }
    }
    #[test]
    fn aligned_page_budget(log in 7u32..15,count in 2u32..30,reserve in 1u32..8){
        let slot=1u32<<log;
        let mut cfg=profile();
        let d=cfg.rx.as_mut().unwrap();
        d.slot=slot;d.front=0;d.max_packet=slot.min(1500)as u16;d.reserve=reserve;
        d.regions.buffers.len=count*slot*2;
        if let Ok(storage)=Storage::new(cfg,4096){
            prop_assert_eq!(storage.entries(),(2*count*slot/storage.unit())as usize);
            prop_assert_eq!(storage.unit(),4096.max(slot));
            prop_assert!((count-reserve)*slot>=storage.unit());
        }
    }
}

#[test]
fn restart_reposting_same_pages_does_not_reuse_transport_header() {
    exercise(Geometry::PCIE, |s, io, c, mmu| {
        let a = s.alloc(4096, 4096);
        let b = s.alloc(4096, 4096);
        let mut header = [0; 64];
        let mut split = Splitter::new(&mut header);
        let mut dst = [0; 128];
        let generation = c.generation();
        for restart in [false, true] {
            post(s, io, c, mmu, 0, &a);
            post(s, io, c, mmu, 1, &b);
            activate(s, c);
            let (lro, data) = if restart {
                deliver(s, io, 0, descriptor(), b"first").unwrap();
                assert_eq!(c.discard(s, 0), Ok(true));
                (Lro::LAST, b"new".to_vec())
            } else {
                (Lro::ON | Lro::FIRST, tcp(0x19, b"old"))
            };
            deliver(
                s,
                io,
                0,
                Rx {
                    lro,
                    ..descriptor()
                },
                &data,
            )
            .unwrap();
            let f = c.peek(s, 0).unwrap().unwrap();
            assert_eq!(f.generation(), c.generation());
            let raw = copy(&a, f);
            let before = dst;
            let result = c.receive(s, 0, |v| v.copy(&raw[..], Some(&mut split), &mut dst));
            assert!(split.pending());
            if restart {
                assert_ne!(f.generation(), generation);
                assert_eq!(result, Err(Fault::Sequence.into()));
                assert_eq!(dst, before);
                assert_eq!(c.peek(s, 0), Ok(Some(f)));
            } else {
                assert_eq!(result, Ok(Some(43)));
                c.stop(s);
                for queue in 0..2 {
                    let m = c.retire(queue).unwrap().unwrap();
                    assert_eq!(io.run(c.flush(io, mmu)), Ok(Some(Change::Retire(m))));
                }
                c.prepare(s).unwrap();
            }
        }
    });
}
