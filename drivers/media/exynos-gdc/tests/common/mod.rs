//! Shared synthetic model setup.
#![allow(dead_code, reason = "shared by independent integration test targets")]
use blit::Storage;
use exynos_gdc::{Config, Controller, Format, Image, Job, Pixel, Revision, Timeouts, Warp, regs};
use exynos_gdc_model::{Model, ModelConfig};
use hw::{Bound, BusAddr, time::us};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub(crate) type Host = Controller<SimMmio<Model>, SimDma<Model>, 2>;
pub(crate) const REV: [Revision; 5] = [
    Revision::V10Evt0,
    Revision::V10Evt1,
    Revision::V1011,
    Revision::V11,
    Revision::V1120,
];
pub(crate) fn fast() -> Timeouts {
    Timeouts {
        reset: Bound::new(us(40), us(2)),
        frame: Bound::new(us(240), us(8)),
    }
}
pub(crate) fn cfg(revision: Revision) -> Config {
    Config {
        revision,
        timeouts: fast(),
    }
}
pub(crate) fn world_with(revision: Revision) -> Sim<Model> {
    let mut config = ModelConfig::new(revision);
    config.queue.register_base = 0x7600_0000;
    Sim::new(
        Model::new(config),
        if revision.wide() {
            BusAddr(0xd_1000_0000)
        } else {
            DMA_BASE
        },
    )
}
pub(crate) fn world() -> Sim<Model> {
    world_with(Revision::V11)
}
pub(crate) fn allocate<const N: usize>(s: &Sim<Model>, bytes: usize) -> [SimDma<Model>; N] {
    let buffers = core::array::from_fn(|_| s.alloc(bytes, 64));
    s.with_device(|m, _| m.map(&buffers).unwrap());
    buffers
}
pub(crate) fn arena(s: &Sim<Model>, bytes: usize) -> (SimDma<Model>, u32) {
    let d = s.alloc(bytes, 64);
    let base = s.with_device(|m, _| {
        m.map_loader(&d);
        m.config().queue.register_base
    });
    (d, base)
}
pub(crate) fn host(s: &Sim<Model>, revision: Revision, dma: bool) -> Host {
    let buffers = allocate(s, 65536);
    let loader = dma.then(|| arena(s, regs::LOADER_BYTES));
    let mut c = Controller::new(s.mmio(), cfg(revision), buffers, loader).unwrap();
    s.run(c.start(s)).unwrap();
    c
}
pub(crate) fn bring_up(s: &Sim<Model>) -> Host {
    host(s, Revision::V11, true)
}
pub(crate) fn image(pixel: Pixel, index: u8) -> Image {
    Image::new(Format::new(pixel), 96, 64, Storage::one(index))
}
pub(crate) fn job() -> Job<'static> {
    Job::new(
        123,
        image(Pixel::Gray8, 0),
        image(Pixel::Gray8, 1),
        Warp::Bypass,
    )
}
