//! Synthetic DMA and timing fixtures.
use blit::{Rect, Storage};
use exynos_g2d::{
    Config, Controller, Family, Format, Image, Job, Layer, Pixel, Result, Timeouts, regs,
};
use exynos_g2d_model::{Model, ModelConfig, Power};
use hw::{Bound, Mmio, time::us};
use sim::{DMA_BASE, Sim, SimDma};

pub(crate) type Core<M, const N: usize, const S: usize> = Controller<M, SimDma<Model>, N, S>;
pub(crate) fn fast() -> Timeouts {
    Timeouts {
        idle: Bound::new(us(200), us(10)),
        reset: Bound::new(us(40), us(5)),
        frame: Bound::new(us(1200), us(20)),
    }
}
pub(crate) fn cfg() -> Config {
    Config {
        timeouts: fast(),
        ..Config::new(Family::Zuma)
    }
}
pub(crate) fn world() -> Sim<Model> {
    world_with(ModelConfig::default())
}
pub(crate) fn world_with(cfg: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(cfg), DMA_BASE)
}

pub(crate) fn image(pixel: Pixel, w: u32, h: u32, id: u8) -> Image {
    Image::new(Format::linear(pixel), w, h, Storage::one(id))
}
pub(crate) fn layer() -> Layer<'static> {
    Layer::image(image(Pixel::Abgr8888, 4, 2, 0), Rect::from_size(4, 2))
}
pub(crate) fn job<'a>(id: u8, layers: &'a [Layer<'a>]) -> Job<'a> {
    Job::new(image(Pixel::Argb8888, 4, 2, id), layers, 30)
}
pub(crate) fn image_memory(s: &Sim<Model>, size: usize) -> SimDma<Model> {
    let d = s.alloc(size, 128);
    s.with_device(|m, _| m.map(&d)).unwrap();
    d
}
pub(crate) fn command_memory(s: &Sim<Model>, slots: usize) -> SimDma<Model> {
    let d = s.alloc(regs::BYTES * slots, 64);
    s.with_device(|m, _| m.lists(&d)).unwrap();
    d
}
pub(crate) fn open<M: Mmio, const N: usize, const S: usize>(
    s: &Sim<Model>,
    m: M,
    cfg: Config,
    size: usize,
) -> Result<Core<M, N, S>> {
    let images = core::array::from_fn(|_| image_memory(s, size));
    Controller::new(m, cfg, images, command_memory(s, S))
}
pub(crate) async fn bring_up<M: Mmio, const N: usize, const S: usize>(
    s: &Sim<Model>,
    c: &mut Core<M, N, S>,
    p: &mut Power,
) -> Result<()> {
    c.start(s, p).await?;
    c.reserve(s, p, &[job(1, &[layer()])]).await?;
    Ok(())
}
