//! Timed Emerald Hill engine with disjoint DMA regions.
use google_eh::{Config, Controller, Layout, PAGE, Timeouts};
use google_eh_model::{Model, buffers};
use hw::{Bound, DmaBuffer, Segment, time::us};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
pub(super) type Engine = Controller<SimMmio<Model>, SimDma<Model>>;
pub(super) const fn fast() -> Timeouts {
    Timeouts {
        global: Bound::new(us(20), us(2)),
        fifo: Bound::new(us(20), us(2)),
        idle: Bound::new(us(50), us(3)),
        compress: Bound::new(us(40), us(2)),
        decompress: Bound::new(us(30), us(3)),
    }
}
pub(super) const fn config(layout: Layout) -> Config {
    Config {
        depth: 4,
        commands: 2,
        layout,
        timeouts: fast(),
        ..Config::LINUX
    }
}
pub(super) fn world_with(cfg: Config, writeback: bool) -> (Sim<Model>, Engine) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let c = Controller::new(s.mmio(), buffers(&s, cfg, writeback), cfg).unwrap();
    (s, c)
}
pub(super) fn page(s: &Sim<Model>, data: &[u8]) -> SimDma<Model> {
    let mut p = s.alloc(PAGE, PAGE as u64);
    p.write_bytes(0, data);
    p.sync_for_device(0, PAGE);
    p
}
pub(super) fn segment(d: &impl DmaBuffer) -> Segment {
    Segment::new(d.bus_addr(), PAGE as u32)
}
