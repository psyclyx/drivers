//! Physical reservations shared by the controller and the firmware reader.
use exynos_snapshot::{Config, Format, Item, Mode, Region, wire};
use exynos_snapshot_model::{Model, ModelConfig};
use hw::BusAddr;
use sim::{DMA_BASE, Sim, SimDma};
pub(crate) const CONFIG: Config = Config {
    cpus: 8,
    mode: Mode::Quick,
    events: Some(Format::ZUMA),
};
pub(crate) fn world() -> (Sim<Model>, [Region<SimDma<Model>>; 4]) {
    let cfg = ModelConfig {
        header: DMA_BASE,
        quick: Some(BusAddr(DMA_BASE.0 + wire::HEADER as u64)),
    };
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let regs = [
        (Item::Header, wire::HEADER),
        (Item::Quick, 4096),
        (Item::Itmon, wire::ITMON_SIZE),
        (Item::Events, Format::ZUMA.bytes()),
    ]
    .map(|(item, n)| Region {
        item,
        virt: 0x1_0000_0000 + (item as u64) * 0x1000_0000,
        memory: s.alloc(n.next_multiple_of(4096), 4096),
    });
    (s, regs)
}
