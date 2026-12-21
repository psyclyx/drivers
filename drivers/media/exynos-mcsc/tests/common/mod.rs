//! Shared synthetic model setup.
#![allow(dead_code, reason = "shared by independent integration test targets")]
use blit::{Address, Engine, Rect, Storage};
use exynos_mcsc::{Config, Controller, Format, Input, Job, Output, Pixel, Source, Timeouts, regs};
use exynos_mcsc_model::{Model, ModelConfig};
use hw::{Bound, BusAddr, time::us};
use sim::{Sim, SimDma, SimMmio};

pub(crate) type Host<const N: usize = 2> = Controller<SimMmio<Model>, SimDma<Model>, N>;
pub(crate) fn fast() -> Timeouts {
    Timeouts {
        reset: Bound::new(us(40), us(2)),
        frame: Bound::new(us(800), us(8)),
    }
}
pub(crate) fn cfg() -> Config {
    Config { timeouts: fast() }
}
pub(crate) fn world_with(mut config: ModelConfig) -> Sim<Model> {
    config.queue.register_base = 0x7600_0000;
    Sim::new(Model::new(config), BusAddr(0xd_1000_0000))
}
pub(crate) fn world() -> Sim<Model> {
    world_with(ModelConfig::default())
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

pub(crate) fn host<const N: usize>(s: &Sim<Model>, bytes: usize, dma: bool) -> Host<N> {
    let buffers = allocate(s, bytes);
    let loader = dma.then(|| arena(s, regs::LOADER_BYTES));
    let mut c = Controller::new(s.mmio(), cfg(), buffers, loader).unwrap();
    s.run(c.start(s)).unwrap();
    c
}
pub(crate) fn bring_up(s: &Sim<Model>) -> Host {
    host(s, 8192, true)
}
pub(crate) const ONE: [Storage; 1] = [Storage::one(0)];
pub(crate) const TWO: [Storage; 1] = [Storage::one(1)];
pub(crate) const BASIC: Output<'static> = Output::new(
    0,
    Rect::from_size(16, 16),
    16,
    16,
    Format::new(Pixel::Gray8),
    &ONE,
);
pub(crate) fn job() -> Job<'static> {
    generated(16, 16, &[BASIC])
}
pub(crate) fn generated<'a>(width: u32, height: u32, outputs: &'a [Output<'a>]) -> Job<'a> {
    Job {
        id: 123,
        input: Input {
            source: Source::Incrementing(0),
            ..Input::new(width, height)
        },
        outputs,
    }
}
pub(crate) fn read<const N: usize>(
    host: &mut Host<N>,
    index: u8,
    offset: u32,
    bytes: usize,
) -> Vec<u8> {
    let mut data = vec![0; bytes];
    host.buffers()
        .read(Address::new(index, offset), &mut data)
        .unwrap();
    data
}
