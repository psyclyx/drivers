//! Simulated three-port camera frontend sharing one first-stage domain
//! and one S2MPU policy. The VID, addresses and stream IDs are test data.

use google_lwis::{Buffer, Direction, platform::dpm::PageFault};
use gs_s2mpu::{self as s2, Granule, Permission};
use hw::{BusAddr, DmaBuffer, dma::Remap};
use iommu::{Access, Reason, inv::Group, lease::Lease, lease::Mapping};
use sim::{DMA_BASE, Device, DmaPages, Sim, SimDma};
use sysmmu_v9::{
    Block, Config, Controller, Domain, Flush, Geometry, Permissions,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::{
    self as mmu, REQUEST, Request, STREAMS, WalkError,
    protected::{self, Fault, Registers},
};

const N: usize = 3;
const VID: u8 = 1;
pub(crate) const PAGE: u64 = 4096;
pub(crate) const BUS: u64 = 0x9_4000_0000;
const ROUTES: [Request; N] = [
    Request {
        pmmu: 0,
        sid: 41,
        ..REQUEST
    },
    Request {
        pmmu: 1,
        sid: 45,
        ..REQUEST
    },
    Request {
        pmmu: 0,
        sid: 49,
        ..REQUEST
    },
];
pub(crate) type Fabric = protected::Group<N>;
pub(crate) type Table = SimDma<Fabric>;

pub(crate) fn tables() -> (Sim<Fabric>, Block<Table>) {
    let tables = Sim::new(Fabric::default(), DMA_BASE);
    let block = Block::new(tables.alloc(ROOT, PAGE)).unwrap();
    (tables, block)
}

/// Reuse the same sparse slots for each job after revoking older mappings.
pub(crate) fn plan<D: DmaBuffer, const P: usize>(
    data: &[D; P],
    directions: [Direction; P],
) -> [Mapping; P] {
    core::array::from_fn(|i| Mapping {
        iova: 0x1_8020_0000 - ((i as u64) << 20),
        pa: data[i].bus_addr().0,
        len: data[i].len() as u64,
        prot: directions[i].protection(),
    })
}

pub(crate) struct Paths<'a> {
    sim: &'a Sim<Fabric>,
    translation: [Controller<'a, Registers<N>, Table>; N],
    protection: [s2::Controller<'a, Registers<N>>; N],
    domain: Domain<Table, 4>,
    rights: s2::Domain<Table>,
}

impl<'a> Paths<'a> {
    pub(crate) fn new(sim: &'a Sim<Fabric>, block: &'a Block<Table>) -> Self {
        let mut rights = s2::Domain::new(19, Granule::K4);
        let size = Granule::K4.table_bytes();
        assert!(
            rights
                .give((BUS >> 30) as u8, sim.alloc(size, size as u64))
                .is_ok()
        );
        let domain = Domain::new(
            sim.alloc(ROOT, PAGE),
            sim.alloc(TABLE * 4, 1024),
            Geometry {
                permissions: Permissions::ReadImpliesWrite,
                ..Geometry::SYSTEM
            },
        )
        .unwrap();
        let protection = core::array::from_fn(|i| {
            let m = Fabric::registers(sim, i).unwrap().1;
            let mut c = s2::Controller::new(
                m,
                &[],
                s2::Config {
                    vids: Some(1 << VID),
                    ..s2::Config::EMBEDDED
                },
            );
            sim.run(c.start(sim)).unwrap();
            sim.run(c.attach(sim, VID, &rights)).unwrap();
            c
        });
        let translation = core::array::from_fn(|i| {
            let m = Fabric::registers(sim, i).unwrap().0;
            let mut c = Controller::new(
                m,
                block,
                Config {
                    vids: 1 << VID,
                    streams: &STREAMS,
                    qos: Some(15),
                    ..Config::SYSTEM
                },
            );
            c.start(sim).unwrap();
            c.attach(sim, 1 << VID, &domain).unwrap();
            c
        });
        Self {
            sim,
            translation,
            protection,
            domain,
            rights,
        }
    }
    fn grant(&mut self, map: Mapping, p: Permission) {
        let flush = self.rights.protect(map.pa, map.len, p).unwrap();
        self.sim
            .run(s2::sync_group(&mut self.protection, self.sim, &flush))
            .unwrap();
        self.rights.complete(flush).unwrap();
    }
    pub(crate) fn install<'m, T: Device>(
        &mut self,
        s: &Sim<T>,
        plan: &'m [Mapping],
    ) -> Lease<'m, Flush> {
        let mut lease = Lease::new(&self.domain, plan).unwrap();
        let mut units = Group::new(&mut self.translation).unwrap();
        self.sim
            .run(lease.activate(self.sim, &mut self.domain, &mut units))
            .unwrap();
        for &m in plan {
            self.grant(m, Permission::from_prot(m.prot));
        }
        let pages = Fabric::dma_pages(self.sim, ROUTES, plan).unwrap();
        s.with_bus(|bus| pages.install(bus));
        lease
    }

    pub(crate) fn enrol<D: DmaBuffer>(
        &self,
        lease: &Lease<'_, Flush>,
        dma: D,
        direction: Direction,
        index: usize,
    ) -> Buffer<Remap<D>> {
        let wrong = Buffer::from_lease(dma, Direction::Bidirectional, lease, &self.domain, index);
        let dma = wrong.err().unwrap();
        Buffer::from_lease(dma, direction, lease, &self.domain, index)
            .ok()
            .unwrap()
    }

    // Reads from a capture-only destination fail at the first stage.
    pub(crate) fn wrong_read(&mut self, m: Mapping) {
        let stream = ROUTES[1];
        let address = m.iova + PAGE + 12;
        let result = self.sim.with_device(|g, cx| {
            g.check(
                cx,
                1,
                Request {
                    address,
                    access: Access::Read,
                    ..stream
                },
            )
        });
        assert_eq!(
            result,
            Err(Fault::Translation(
                1,
                WalkError::Translation(mmu::Abort::Permission)
            ))
        );
        let c = &mut self.translation[1];
        let e = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
        assert_eq!(
            (e.vid, e.sid(), e.pmmu()),
            (VID, Some(stream.sid), Some(stream.pmmu))
        );
        let fault = iommu::Fault::from(e);
        assert_eq!(
            (fault.access, fault.reason),
            (Access::Read, Reason::Permission)
        );
        let page = PageFault::from_sysmmu(fault);
        assert_eq!(page.address, BusAddr(address));
        assert_eq!(page.flags, 1);
        assert_eq!(page.payload()[..8], address.to_le_bytes());
        assert_eq!(page.payload()[8..], 1u64.to_le_bytes());
        c.on_irq(e).unwrap();
        assert!(!self.sim.irq_asserted());
    }

    // The AP compatibility mode expands reads to writes. Independently
    // enforce the read-only grant when the buffer becomes a replay source.
    pub(crate) fn wrong_write(&mut self, m: Mapping) {
        let stream = ROUTES[2];
        let result = self.sim.with_device(|g, cx| {
            g.check(
                cx,
                2,
                Request {
                    address: m.iova + 7,
                    access: Access::Write,
                    ..stream
                },
            )
        });
        assert_eq!(
            result,
            Err(Fault::Protection(2, gs_s2mpu_model::Abort::Permission))
        );
        let c = &mut self.protection[2];
        let e = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
        assert_eq!((e.address, e.vid, e.sid()), (m.pa + 7, VID, stream.sid));
        let (id, fault) = c.on_irq(e).unwrap();
        assert_eq!(id, Some(19));
        assert_eq!(fault.access, Access::Write);
        assert!(!self.sim.irq_asserted());
    }

    // Called after every path has stopped.
    pub(crate) fn release<T: Device, const P: usize>(
        &mut self,
        s: &Sim<T>,
        mut lease: Lease<'_, Flush>,
        pages: [Remap<SimDma<T>>; P],
        mut unmap: impl FnMut(&mut T, &Remap<SimDma<T>>) -> bool,
    ) -> [SimDma<T>; P] {
        s.with_bus(|bus| DmaPages::new(PAGE as u32).unwrap().install(bus));
        for dma in &pages {
            assert!(s.with_device(|m, _| unmap(m, dma)));
        }
        self.sim
            .run(lease.release(
                self.sim,
                &mut self.domain,
                &mut Group::new(&mut self.translation).unwrap(),
            ))
            .unwrap();
        assert!(lease.is_clear());
        assert_eq!(self.domain.free_pages(), 4);
        for &m in lease.mappings() {
            self.grant(m, Permission::None);
            assert_eq!(self.rights.permission(m.pa), Permission::None);
        }
        pages.map(Remap::into_inner)
    }

    pub(crate) fn stop(mut self) {
        for c in &mut self.translation {
            c.block(self.sim, 1 << VID).unwrap();
        }
        for p in &mut self.protection {
            self.sim.run(p.detach(self.sim, VID)).unwrap();
            self.sim.run(p.stop(self.sim)).unwrap();
        }
        for c in &mut self.translation {
            c.stop(self.sim).unwrap();
        }
    }
}
