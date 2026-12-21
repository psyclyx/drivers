//! One modem master and four disjoint windows behind a PCIe SysMMU.
use super::super::{Stack, fixture};
use cpif::{Protocol, pktproc::Address};
use exynos_cpif::{Buffers, Capabilities, Controller as Ipc};
use exynos_cpif_model::{Model as Radio, ModelConfig as RadioConfig};
use exynos_pcie::Direction;
use exynos_pktproc::{Config, Controller as Packet, Downlink, Region as Area, Regions, Uplink};
use exynos_pktproc_model::{Model as Network, ModelConfig as NetworkConfig};
use hw::{BusAddr, DmaBuffer, Instant, dma::Remap, time::us};
use iommu::Prot;
use s51xx_power::memory::{Mappings, Region};
use sim::{Ctx, Device, DmaPages, Sim, SimDma, SimMmio, Width};
use sysmmu_v9::{Config as MmuConfig, Controller, Domain, Mode};
use sysmmu_v9_model::{Model, REQUEST, STREAMS};

const NET: BusAddr = BusAddr(fixture::BASE.0 + 0x2_0000);
const PACKETS: Config = Config {
    protocol: Protocol::Sit,
    address: Address::Bits32,
    base: 0x4100_0000,
    extended: true,
    rx: Some(Downlink {
        slot: 512,
        front: 64,
        exclusive: true,
        ..Downlink::sockets(
            Regions {
                info: Area::new(0, 4096),
                descriptors: Area::new(4096, 4096),
                buffers: Area::new(8192, 16384),
            },
            4,
            400,
        )
    }),
    tx: Some(Uplink {
        regions: Regions {
            info: Area::new(24576, 4096),
            descriptors: Area::new(28672, 4096),
            buffers: Area::new(32768, 16384),
        },
        max_packet: 512,
        queues: 2,
        padding: true,
        ack_only: true,
    }),
};

pub(super) type Tables = Domain<SimDma<Model>, 1>;
pub(super) type Unit<'a> = Controller<'a, SimMmio<Model>, SimDma<Model>>;
pub(super) const CFG: MmuConfig<'static> = MmuConfig {
    vids: 2,
    mode: Mode::Pcie,
    streams: &STREAMS,
    ..MmuConfig::SYSTEM
};
type Backing = Remap<SimDma<Peer>>;
pub(super) struct Client {
    pub(super) s: Sim<Peer>,
    pub(super) ipc: Ipc<Backing>,
    pub(super) packet: Packet<Backing>,
}
pub(super) struct Peer {
    pub(super) radio: Radio,
    pub(super) network: Network,
}
impl Peer {
    fn new() -> Self {
        let mut link = fixture::config();
        link.caps = [(Capabilities::UPLINK | Capabilities::EXTENDED).0, 0];
        let radio = Radio::new(RadioConfig {
            link,
            caps: link.caps,
            base: fixture::BASE,
            bytes: fixture::BYTES,
            msi: Some(fixture::MSI),
            delay: us(70),
        })
        .unwrap();
        let network = Network::new(NetworkConfig::for_window(PACKETS, NET).unwrap());
        Self { radio, network }
    }
}
impl Device for Peer {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, width: Width) -> u64 {
        self.radio.mmio_read(cx, off, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, width: Width, value: u64) {
        self.radio.mmio_write(cx, off, width, value);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.radio.tick(cx)
    }
    fn irq_asserted(&self) -> bool {
        self.radio.irq_asserted() || self.network.irq_asserted()
    }
}

pub(super) struct Ram {
    s: Sim<Peer>,
    data: [SimDma<Peer>; 4],
}
impl Ram {
    pub(super) fn allocate() -> (Self, [Region; 4]) {
        let peer = Peer::new();
        let bytes = peer.network.config().bytes;
        assert!(bytes.is_multiple_of(4096));
        let s = Sim::new(peer, BusAddr(0x5_3000_0000));
        let data = [fixture::BYTES, 4096, 4096, bytes].map(|n| s.alloc(n as usize, 4096));
        let bases = [fixture::BASE, fixture::MSI, fixture::MSI.offset(4096), NET];
        let regions = core::array::from_fn(|i| Region {
            iova: bases[i].0,
            physical: data[i].bus_addr().0,
            bytes: data[i].len() as u64,
            permissions: Prot::RW,
        });
        (Self { s, data }, regions)
    }
    pub(super) fn bind(self, static_maps: &Mappings<'_, Tables>) -> Client {
        let [ipc, msi, gnss, packet] = self.data;
        let link = self.s.with_device(|m, _| m.radio.config().link);
        let ipc = Ipc::new(
            Buffers {
                ipc: static_maps.remap(0, ipc).ok().unwrap(),
                msi: Some(static_maps.remap(1, msi).ok().unwrap()),
                gnss: Some(static_maps.remap(2, gnss).ok().unwrap()),
            },
            link,
        )
        .unwrap();
        let packet = Packet::new(static_maps.remap(3, packet).ok().unwrap(), PACKETS).unwrap();
        Client {
            s: self.s,
            ipc,
            packet,
        }
    }
}
impl Client {
    pub(super) fn route(&self, platform: &Stack, mm: &Sim<Model>, regions: [Region; 4]) {
        let pages = sysmmu_v9_model::dma_pages(
            mm,
            REQUEST,
            &regions.map(Into::into),
            |entry| Some(BusAddr(entry.iova)),
            |address| {
                platform
                    .rc
                    .with_device(|m, _| m.translate(Direction::Inbound, 0, address.0))
            },
        )
        .unwrap();
        self.s.with_bus(|bus| pages.install(bus));
    }
    pub(super) fn isolate(&self) {
        self.s.with_bus(|bus| {
            DmaPages::new(4096).unwrap().install(bus);
            assert!(bus.try_read(fixture::MSI, &mut [0]).is_err());
            assert!(bus.try_write(NET, &[0]).is_err());
        });
    }
    pub(super) fn reset(&mut self) {
        self.ipc.stop(&self.s);
        self.packet.stop(&self.s);
        self.s.with_device(|m, _| *m = Peer::new());
    }
}
