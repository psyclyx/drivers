//! Three independent v500 contexts. The two OPE requesters share one
//! address space, while TFE and the capture command dispatcher are
//! separate. Ranges and stream keys are purely synthetic.
use super::{D, Fabric, Lists};
use hw::{BusAddr, DmaBuffer, dma::Remap};
use iommu::{
    Prot,
    lease::{Lease, Mapping},
};
use qcom_cdm_model::CdmModel;
use sim::{DMA_BASE, Device, DmaFault, DmaPages, Sim, SimDma, SimMmio};
use smmu_v2::{Config, Controller, Domain, Flush, Policy, Stream};
use smmu_v2_model::{BYTES, FIRST, Model as V500, dma_pages};

const BLOCK: usize = 4096;
const CAPTURE: u16 = FIRST + 3;
const DISPATCH: u16 = FIRST + 6;
const PROCESS: u16 = FIRST + 9;
const PROGRAM: u16 = FIRST + 12;

type Host = Controller<SimMmio<V500>>;
const TABLES: usize = 6;
type Table = Domain<SimDma<V500>, TABLES>;

#[derive(Default)]
pub(crate) struct Mappings(Option<[Mapping; 5]>);

struct Space<'a> {
    table: Table,
    lease: Lease<'a, Flush>,
}
impl<'a> Space<'a> {
    fn new(
        mm: &Sim<V500>,
        host: &mut Host,
        bank: u8,
        streams: &[u16],
        maps: &'a [Mapping],
    ) -> Self {
        let mut table =
            Table::new(mm.alloc(BLOCK, BLOCK as u64), host.domain(bank).unwrap()).unwrap();
        for _ in 1..TABLES {
            assert!(table.give(mm.alloc(BLOCK, BLOCK as u64)).is_ok());
        }
        for &sid in streams {
            mm.run(host.attach(mm, Stream::exact(sid), &table, Policy::DEFAULT))
                .unwrap();
        }
        let mut lease = Lease::new(&table, maps).unwrap();
        mm.run(lease.activate(mm, &mut table, host)).unwrap();
        Self { table, lease }
    }
    fn bind<D: DmaBuffer>(&self, index: usize, buffer: D) -> Remap<D> {
        self.lease
            .remap(&self.table, index, buffer)
            .unwrap_or_else(|_| panic!("unmapped buffer {index}"))
    }
    fn release(mut self, mm: &Sim<V500>, host: &mut Host, streams: &[u16]) {
        mm.run(self.lease.release(mm, &mut self.table, host))
            .unwrap();
        assert!(self.lease.is_clear());
        for &sid in streams {
            mm.run(host.detach(mm, Stream::exact(sid))).unwrap();
        }
    }
}

pub(super) struct Translation<'a> {
    mm: Sim<V500>,
    host: Host,
    capture: Space<'a>,
    dispatch: Space<'a>,
    process: Space<'a>,
    writer: DmaPages,
    reader: DmaPages,
}

pub(super) struct Buffers<'a> {
    pub routes: Translation<'a>,
    pub arena: D,
    pub target: D,
    pub lists: [Lists; 2],
}

fn allocate<M: Device>(s: &Sim<M>, bytes: usize) -> SimDma<M> {
    s.alloc(bytes.next_multiple_of(BLOCK), BLOCK as u64)
}

fn map(d: &impl DmaBuffer, iova: u64, prot: Prot) -> Mapping {
    assert!(d.bus_addr().0 > u64::from(u32::MAX));
    Mapping {
        iova,
        pa: d.bus_addr().0,
        len: d.len() as u64,
        prot,
    }
}

impl Mappings {
    pub(super) fn install<'a>(
        &'a mut self,
        s: &Sim<Fabric>,
        bytes: usize,
        commands: [&Sim<CdmModel>; 2],
        size: usize,
    ) -> Buffers<'a> {
        let mm = Sim::new(V500::default(), DMA_BASE);
        let mut host = Controller::new(mm.mmio(), Config::v500(BYTES));
        mm.run(host.start(&mm)).unwrap();
        let arena = allocate(s, bytes);
        let target = allocate(s, 256);
        let [dispatch, process] = commands;
        let a = allocate(dispatch, size);
        let b = allocate(process, size);
        // Preserve the same IOVA for the zero-copy hand-off. No other
        // addresses need to coincide between the three contexts.
        let im = map(&arena, 0x90_0000, Prot::WRITE);
        let maps = self.0.insert([
            im,
            map(&a, 0x60_0000, Prot::READ),
            Mapping {
                prot: Prot::READ,
                ..im
            },
            map(&target, 0x10_0000, Prot::WRITE),
            map(&b, 0x30_0000, Prot::READ),
        ]);
        let tfe = Space::new(&mm, &mut host, 1, &[CAPTURE], &maps[..1]);
        let cdm = Space::new(&mm, &mut host, 2, &[DISPATCH], &maps[1..2]);
        let ope = Space::new(&mm, &mut host, 3, &[PROCESS, PROGRAM], &maps[2..]);

        // Each simulated master gets the subset of its context backed
        // by that bus. ECATS verifies every page and read-only denial.
        let writer = dma_pages(&mm, &mut host, CAPTURE, &maps[..1]).unwrap();
        let reader = dma_pages(&mm, &mut host, PROCESS, &maps[2..4]).unwrap();
        for (bus, stream, i) in [(dispatch, DISPATCH, 1), (process, PROGRAM, 4)] {
            let pages = dma_pages(&mm, &mut host, stream, &maps[i..=i]).unwrap();
            bus.with_bus(|b| {
                pages.install(b);
                let addr = BusAddr(maps[i].iova);
                assert_eq!(b.try_write(addr, &[0]), Err(DmaFault::Rejected(addr)));
            });
        }
        Buffers {
            arena: tfe.bind(0, arena),
            target: ope.bind(1, target),
            lists: [cdm.bind(0, a), ope.bind(2, b)],
            routes: Translation {
                mm,
                host,
                capture: tfe,
                dispatch: cdm,
                process: ope,
                writer,
                reader,
            },
        }
    }
}

impl Translation<'_> {
    pub(super) fn capture(&self, s: &Sim<Fabric>) {
        let im = self.capture.lease.mappings()[0];
        s.with_bus(|bus| {
            self.writer.clone().install(bus);
            for addr in [BusAddr(im.iova), BusAddr(im.pa)] {
                assert_eq!(bus.try_read(addr, &mut [0]), Err(DmaFault::Rejected(addr)));
            }
        });
    }
    pub(super) fn process(&self, s: &Sim<Fabric>) {
        let maps = self.process.lease.mappings();
        s.with_bus(|bus| {
            self.reader.clone().install(bus);
            let src = BusAddr(maps[0].iova);
            let dst = BusAddr(maps[1].iova);
            assert_eq!(bus.try_write(src, &[0]), Err(DmaFault::Rejected(src)));
            assert_eq!(bus.try_read(dst, &mut [0]), Err(DmaFault::Rejected(dst)));
        });
    }
    pub(super) fn release(mut self, s: &Sim<Fabric>, commands: [&Sim<CdmModel>; 2]) {
        // Close the master routes before retiring and flushing tables.
        s.with_bus(|b| DmaPages::new(BLOCK as u32).unwrap().install(b));
        for bus in commands {
            bus.with_bus(|b| DmaPages::new(BLOCK as u32).unwrap().install(b));
        }
        self.process
            .release(&self.mm, &mut self.host, &[PROGRAM, PROCESS]);
        self.dispatch.release(&self.mm, &mut self.host, &[DISPATCH]);
        self.capture.release(&self.mm, &mut self.host, &[CAPTURE]);
        self.mm.run(self.host.stop(&self.mm)).unwrap();
    }
}
