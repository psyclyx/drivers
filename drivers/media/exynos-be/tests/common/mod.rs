//! Synthetic fixtures shared by command, pipeline and fault tests.
#![allow(dead_code, reason = "shared by independent integration test targets")]
use blit::{Address, Engine};
use blit_model::Sample;
use exynos_be::{Block, Completion, Config, Controller, Job, Size, Timeouts};
use exynos_be_model::{Model, ModelConfig};
use hw::{Bound, BusAddr, time::us};
use sim::{Sim, SimDma, SimMmio};

pub(crate) type Host<const N: usize = 2> = Controller<SimMmio<Model>, SimDma<Model>, N>;
pub(crate) const fn fast() -> Timeouts {
    Timeouts {
        reset: Bound::new(us(40), us(2)),
        frame: Bound::new(us(800), us(8)),
    }
}
pub(crate) fn cfg(block: Block) -> Config {
    Config {
        timeouts: fast(),
        ..Config::new(block)
    }
}
pub(crate) fn world_with(mut model: ModelConfig) -> Sim<Model> {
    model.queue.register_base = 0x7300_0000;
    Sim::new(Model::new(model), BusAddr(0x1200_0000))
}
pub(crate) fn world(block: Block) -> Sim<Model> {
    world_with(ModelConfig::new(block))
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
pub(crate) fn host<const N: usize>(s: &Sim<Model>, bytes: usize, loader: bool) -> Host<N> {
    let model = s.with_device(|m, _| m.config());
    let mut config = cfg(model.block);
    config.interrupts = model.interrupts;
    let buffers = allocate(s, bytes);
    let mut host =
        Controller::new(s.mmio(), config, buffers, loader.then(|| arena(s, 8192))).unwrap();
    s.run(host.start(s)).unwrap();
    host
}
pub(crate) fn square() -> Size {
    Size::new(16, 16).unwrap()
}
pub(crate) fn feed(s: &Sim<Model>, size: Size, luma: u8) {
    let [w, h] = size.dimensions();
    let n = (w * h) as usize;
    s.with_device(|m, _| {
        match m.config().block {
            Block::Rgbp => m.feed_bayer(w, h, &vec![u16::from(luma) * 257; n]),
            _ => m.feed(w, h, &vec![Sample::from_bytes([luma, 128, 128, 255]); n]),
        }
        .unwrap();
    });
}
pub(crate) fn finish<const N: usize>(s: &Sim<Model>, host: &mut Host<N>) -> Completion {
    let result = s.run(host.wait(s));
    s.with_device(|m, _| assert_eq!(m.error(), None, "frame result {result:?}"));
    result.unwrap()
}
pub(crate) fn render<const N: usize>(
    s: &Sim<Model>,
    host: &mut Host<N>,
    job: Job<'_>,
) -> Completion {
    let ticket = host.submit(s, job).unwrap();
    let done = finish(s, host);
    assert_eq!((done.ticket, done.id), (ticket, job.id));
    assert!(done.events.ended);
    done
}
pub(crate) fn read<const N: usize>(
    host: &mut Host<N>,
    index: u8,
    offset: u32,
    n: usize,
) -> Vec<u8> {
    let mut bytes = vec![0; n];
    host.buffers()
        .read(Address::new(index, offset), &mut bytes)
        .unwrap();
    bytes
}
