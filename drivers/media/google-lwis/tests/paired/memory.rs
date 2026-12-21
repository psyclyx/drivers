//! Paired camera buffers cross page boundaries on both directions of DMA.

pub(super) use crate::common::memory::Paths;
use crate::common::memory::{BUS, Fabric, PAGE, Table, tables};
use google_lwis::{
    Direction,
    zuma::capture::{Channel, Port, Surface},
};
use google_lwis_model::capture::{Core, pointer};
use hw::{BusAddr, dma::Remap};
use iommu::lease::Lease;
use sim::{Sim, SimDma};
use sysmmu_v9::{Block, Flush};

const SIZE: usize = 8192;
type Frame = SimDma<Core>;
type Page = Remap<Frame>;

pub(super) fn world() -> (Sim<Core>, Sim<Fabric>, Block<Table>, [Frame; 2]) {
    let s = Sim::new(Core::default(), BusAddr(BUS));
    let (tables, block) = tables();
    let data = core::array::from_fn(|_| s.alloc(SIZE, PAGE));
    (s, tables, block, data)
}

impl Paths<'_> {
    pub(super) fn channels(
        &self,
        s: &Sim<Core>,
        lease: &Lease<'_, Flush>,
        frames: [Frame; 2],
        ports: [Port; 2],
        surfaces: [Surface; 2],
    ) -> [Channel<Page>; 2] {
        let mut index = 0;
        frames.map(|dma| {
            let i = index;
            index += 1;
            let port = ports[i];
            let direction = if port.reads() {
                Direction::ToDevice
            } else {
                Direction::FromDevice
            };
            let image = self.enrol(lease, dma, direction, i);
            let span = image.span(0, SIZE).unwrap();
            assert_eq!(span.address().0, lease.mappings()[i].iova);
            s.with_device(|m, _| m.map_span(span));
            Channel::new(port, pointer(port), image, surfaces[i]).unwrap()
        })
    }
}
