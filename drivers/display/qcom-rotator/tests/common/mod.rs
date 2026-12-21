//! Small synthetic frames and independent register windows.
use blit::Storage;
use hw::{Bound, Mmio, Window, time::us};
use qcom_rotator::{
    Client, Config, Controller, Format, Image, Interface, Job, Limits, Mode, Pixel, Qos, Remap,
    Result, Timeouts,
};
use qcom_rotator_model::{Model, ModelConfig, Power, VBIF_BASE};
use sim::{DMA_BASE, Sim, SimDma};

pub(crate) type Core<M, const N: usize> = Controller<M, Window<M>, SimDma<Model>, N>;
pub(crate) fn fast() -> Timeouts {
    Timeouts {
        reset: Timeouts::LINUX.reset,
        frame: Bound::new(us(1200), us(12)),
        inline: Bound::new(us(2500), us(20)),
        halt: Bound::new(us(100), us(5)),
    }
}
pub(crate) fn cfg() -> Config {
    let mut interface = Interface::new(3, 12);
    interface.memory = Some([3, 4]);
    interface.remap = Remap::Eight([0, 1, 2, 3, 3, 4, 5, 6]);
    interface.limits = Limits::new(9, 11);
    interface.gather = true;
    let mut cfg = Config::new(Mode::RegisterDma, interface);
    cfg.timeouts = fast();
    cfg.highest_bank = 2;
    cfg.minimum_access = 1;
    cfg.swizzle = true;
    cfg.slices = 1 << 4;
    let lut = Client {
        prefetch: true,
        request: Some([0x1289, 0x3487]),
        danger: Some(0x5555),
        safe: Some(0xffff),
    };
    cfg.offline = Qos {
        input: lut,
        output: lut,
    };
    cfg
}
pub(crate) fn world() -> Sim<Model> {
    world_with(ModelConfig::default())
}
pub(crate) fn world_with(cfg: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(cfg), DMA_BASE)
}
pub(crate) fn alloc(s: &Sim<Model>, size: usize) -> SimDma<Model> {
    let d = s.alloc(size, 4096);
    s.with_device(|m, _| m.map(&d)).unwrap();
    d
}
pub(crate) fn image(pixel: Pixel, w: u32, h: u32, id: u8) -> Image {
    Image::new(Format::linear(pixel), w, h, Storage::one(id))
}
pub(crate) fn job(output: u8) -> Job {
    Job::new(
        image(Pixel::Abgr8888, 8, 6, 0),
        image(Pixel::Argb8888, 8, 6, output),
        30,
    )
}
pub(crate) fn open<M: Mmio + Clone, const N: usize>(
    s: &Sim<Model>,
    m: M,
    cfg: &Config,
    size: usize,
) -> Result<Core<M, N>> {
    Controller::new(
        m.clone(),
        Window::new(m, VBIF_BASE),
        *cfg,
        core::array::from_fn(|_| alloc(s, size)),
        Some(alloc(s, 64)),
    )
}
pub(crate) async fn bring_up<M: Mmio, const N: usize>(
    s: &Sim<Model>,
    c: &mut Core<M, N>,
    p: &mut Power,
) -> Result<()> {
    c.start(s, p).await?;
    c.reserve(s, p, &[job(1)]).await?;
    Ok(())
}

pub(crate) fn private(
    s: &Sim<Model>,
    d: SimDma<Model>,
) -> hw::dma::memory::Protected<SimDma<Model>> {
    use hw::{DmaBuffer, Segment, dma::memory::Protected};
    s.with_device(|m, _| m.map_protected(&d)).unwrap();
    let segment = Segment::new(d.bus_addr(), d.len() as u32);
    Protected::new(d, segment)
}
