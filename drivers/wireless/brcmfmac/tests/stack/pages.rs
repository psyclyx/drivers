//! Snapshot only after the actual ATU and page walker resolve each
//! address. Rebuild the view after link and translation resume.
use super::{D, HEADER, KEY, M, S};
use brcmfmac::{Buffer, Completion, Control, Device, Poll, Ring};
use brcmfmac_model::Station;
use exynos_pcie::Direction;
use exynos_pcie_model::PortModel;
use hw::{BusAddr, DmaBuffer, Segment, dma::Remap};
use iommu::{Prot, lease::Mapping};
use sim::{DmaPages, Sim, SimDma, SimMmio};
use sysmmu_v9::{
    Block, Config, Controller, Domain, Geometry, Mode,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::{Model, REQUEST, Request, STREAMS};

const PCI: u64 = 0x1_0002_0000;
const AXI: u64 = 0x9_0002_0000;
const PAGE: u64 = 4096;
const ACCESS: [Prot; 5] = [
    Prot(Prot::READ.0 | Prot::WRITE.0),
    Prot::READ,
    Prot::WRITE,
    Prot::READ,
    Prot::WRITE,
];

type Page = Remap<D>;
pub(super) type Radio<'a> = Device<'a, M, Page>;

pub(super) struct Pages<'a> {
    sim: &'a Sim<Model>,
    unit: Controller<'a, SimMmio<Model>, SimDma<Model>>,
    domain: Domain<SimDma<Model>, 1>,
    mappings: [Mapping; 5],
    control: Control<Page>,
    tx: Page,
    rx: Page,
}

impl<'a> Pages<'a> {
    pub(super) fn new(
        s: &S,
        rc: &Sim<PortModel>,
        mm: &'a Sim<Model>,
        block: &'a Block<SimDma<Model>>,
    ) -> (Self, Page) {
        let mut unit = Controller::new(
            mm.mmio(),
            block,
            Config {
                mode: Mode::Pcie,
                vids: 2,
                streams: &STREAMS,
                ..Config::SYSTEM
            },
        );
        let mut domain =
            Domain::new(mm.alloc(ROOT, 4096), mm.alloc(TABLE, 1024), Geometry::PCIE).unwrap();
        unit.start(mm).unwrap();
        unit.attach(mm, 2, &domain).unwrap();
        let mut mappings = [Mapping::EMPTY; 5];
        let [rings, tx, rx, input, response] = core::array::from_fn(|i| {
            let dma = s.alloc(PAGE as usize, PAGE);
            let at = PAGE * i as u64;
            let pa = dma.bus_addr().0;
            assert_ne!(pa, PCI + at);
            assert_ne!(pa, AXI + at);
            mappings[i] = Mapping {
                iova: AXI + at,
                pa,
                len: PAGE,
                prot: ACCESS[i],
            };
            let flush = domain
                .map(mm, AXI + at, pa, PAGE, ACCESS[i])
                .unwrap()
                .unwrap();
            unit.sync(mm, &flush).unwrap();
            domain.flushed(flush);
            Remap::new(dma, BusAddr(PCI + at)).ok().unwrap()
        });
        let control = Control::new(input, response);
        let pages = Self {
            sim: mm,
            unit,
            domain,
            mappings,
            control,
            tx,
            rx,
        };
        pages.capture(s, rc);
        s.with_device(|m, _| {
            let mut station = Station::new(KEY.source.0, Vec::new());
            station
                .values
                .insert((0, String::from("cap")), b"host_sfhllc rco\0".to_vec());
            m.station = Some(station);
        });
        (pages, rings)
    }

    fn capture(&self, s: &S, rc: &Sim<PortModel>) {
        let pages = sysmmu_v9_model::dma_pages(
            self.sim,
            REQUEST,
            &self.mappings,
            |m| Some(BusAddr(PCI + (m.iova - AXI))),
            |addr| rc.with_device(|m, _| m.translate(Direction::Inbound, 0, addr.0)),
        )
        .unwrap();
        s.with_bus(|bus| {
            pages.install(bus);
            assert!(bus.try_write(self.tx.bus_addr(), &[0]).is_err());
            assert!(bus.try_read(self.rx.bus_addr(), &mut [0]).is_err());
        });
    }

    fn isolate(s: &S) {
        s.with_bus(|bus| {
            DmaPages::new(PAGE as u32).unwrap().install(bus);
            assert!(bus.try_write(BusAddr(PCI), &[0]).is_err());
        });
    }

    pub(super) fn suspend(&mut self, s: &S) {
        Self::isolate(s);
        self.unit.suspend(self.sim).unwrap();
    }

    pub(super) fn resume(&mut self, s: &S, rc: &Sim<PortModel>) {
        self.unit.resume(self.sim).unwrap();
        self.capture(s, rc);
    }

    pub(super) fn stop(mut self, s: &S) {
        Self::isolate(s);
        let flush = self.domain.unmap(AXI, PAGE * ACCESS.len() as u64).unwrap();
        self.unit.sync(self.sim, &flush).unwrap();
        self.domain.flushed(flush);
        let req = Request {
            address: AXI,
            ..REQUEST
        };
        assert!(self.sim.with_device(|m, cx| m.translate(cx, req)).is_err());
        self.unit.stop(self.sim).unwrap();
    }

    // Distinct DMA ranges inside a write-only page. Four completions
    // require an extension, which wraps independently of the posts.
    fn receive_batch(&mut self, s: &S, d: &mut Radio<'_>) {
        if d.aggregation().modes().is_empty() {
            return;
        }
        let frames = [[0x11; 32], [0x22; 32], [0x33; 32], [0x44; 32]];
        self.rx.sync_for_device(0, 512);
        for i in [0, 2] {
            let pair =
                [i, i + 1].map(|j| (Segment::new(self.rx.bus_addr().offset(j * 128), 128), j));
            d.post_pair(s, pair).unwrap();
        }
        let records = frames.each_ref().map(|frame| (&frame[..], 0, 0x800));
        s.with_device(|m, cx| assert_eq!(m.receive_many(cx, 0, &records), 4));
        d.on_irq(d.controller().irq_handle().take_irq().unwrap());
        for (i, frame) in frames.iter().enumerate() {
            assert!(
                matches!(d.poll(s,Ring::Receive),Ok(Poll::Item(Completion::Receive{cookie,offset:8,length:32,flags:0x800,..})) if cookie==i as u64)
            );
            let at = i * 128 + 8;
            let mut got = [0; 32];
            self.rx.sync_for_cpu(at, 32);
            self.rx.read_bytes(at, &mut got);
            assert_eq!(&got, frame);
        }
    }
    pub(super) fn traffic(&mut self, s: &S, d: &mut Radio<'_>) {
        d.check_firmware(s).unwrap();
        assert_eq!(
            s.run(self.control.session(d, s, 0, |_| panic!()).version()),
            Ok(2)
        );
        if !d.offloads().host_llc {
            let features = s
                .run(
                    self.control
                        .session(d, s, 0, |_| panic!())
                        .discover_offloads(&mut [0; 32]),
                )
                .unwrap();
            assert!(features.host_llc);
        }
        for i in 0u64..6 {
            self.receive_batch(s, d);
            self.rx.sync_for_device(0, 128);
            if i % 2 == 0 {
                self.tx.write_bytes(0, &i.to_le_bytes());
                self.tx.sync_for_device(0, 8);
                d.transmit(s, 2, &HEADER, 3, Segment::new(self.tx.bus_addr(), 8), i)
                    .unwrap();
            } else {
                self.tx
                    .write_bytes(brcmfmac::HostFrame::PREFIX, &i.to_le_bytes());
                let frame = brcmfmac::HostFrame::prepare(HEADER, &mut self.tx, 0, 8, None).unwrap();
                d.transmit_llc(s, 2, frame, 3, i).unwrap();
            }
            d.post(s, Buffer::Receive, Segment::new(self.rx.bus_addr(), 128), i)
                .unwrap();
            s.with_device(|m, cx| {
                assert_eq!(&m.transmitted.last().unwrap()[14..], &i.to_le_bytes());
                assert!(m.receive(cx, 0, &(!i).to_le_bytes(), 0));
            });
            assert!(s.irq_asserted());
            d.on_irq(d.controller().irq_handle().take_irq().unwrap());
            assert_ne!(d.take_pending().0, 0);
            assert!(
                matches!(d.poll(s,Ring::Transmit),Ok(Poll::Item(Completion::Transmit{cookie,..})) if cookie==i)
            );
            assert!(
                matches!(d.poll(s,Ring::Receive),Ok(Poll::Item(Completion::Receive{cookie,offset:8,length:8,..})) if cookie==i)
            );
            self.rx.sync_for_cpu(8, 8);
            assert_eq!(self.rx.read_u64_le(8), !i);
        }
        assert_eq!(d.outstanding().count(), 0);
    }
}
