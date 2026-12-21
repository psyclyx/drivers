//! Display channel fixtures.
#![allow(dead_code)]
use exynos_dpp::{Channel, Config, Controller, Timeouts};
use exynos_dpp_model::{Engine, bind};
use hw::{Bound, BusAddr, Segment, Window, time::us};
use scanout::{Format, Image, Layer, Plane};
use sim::{DMA_BASE, Sim, SimMmio};
pub(crate) fn fast() -> Timeouts {
    let b = Bound::new(us(80), us(10));
    Timeouts {
        reset: b,
        idle: b,
        frame: b,
    }
}
pub(crate) fn config(channel: Channel) -> Config {
    Config {
        timeouts: fast(),
        recovery: 400_000,
        ..Config::new(channel)
    }
}
pub(crate) fn world(channel: Channel) -> (Sim<Engine>, Controller<Window<SimMmio<Engine>>>) {
    let s = Sim::new(Engine::default(), DMA_BASE);
    let mut c = bind(s.mmio(), config(channel)).unwrap();
    s.run(c.configure(&s)).unwrap();
    (s, c)
}
pub(crate) fn rgb() -> Layer {
    Layer::full(Image::rgb(
        fb::Geometry::packed(64, 64, fb::Format::Argb8888).unwrap(),
        Segment::new(DMA_BASE, 64 * 64 * 4),
    ))
}
pub(crate) fn yuv() -> Layer {
    let y = Plane::new(Segment::new(BusAddr(0x1000), 0x8000), 128);
    let uv = Plane::new(Segment::new(BusAddr(0x9000), 0x4000), 128);
    Layer::full(Image {
        width: 128,
        height: 64,
        format: Format::Nv12,
        planes: [y, uv, Plane::EMPTY, Plane::EMPTY],
    })
}
