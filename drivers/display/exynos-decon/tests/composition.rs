//! Read pixels through DPP DMA and mix them over a solid background.
mod common;
use exynos_decon::{Frame, Source, Window};
use exynos_dpp::{Channel, Config, Frame as Input};
use exynos_dpp_model::{Engine, bind};
use hw::DmaBuffer;
use scanout::{Alpha, Blend, Image, Layer, Plane, Rect};
use sim::{DMA_BASE, Sim};

#[test]
fn composite() {
    let cfg = common::config();
    let (s, mut mixer) = common::world(cfg);
    let input = Sim::new(Engine::default(), DMA_BASE);
    let mut dpp = bind(input.mmio(), Config::new(Channel::Graphics(8))).unwrap();
    input.run(dpp.configure(&input)).unwrap();
    let mut data = input.alloc(4096, 64);
    data.write_u32_le(12, 0x80ff_0000);
    let plane = Plane::prepare(&data, 0, 4096, 128).unwrap();
    let mut layer = Layer::full(Image::rgb(
        fb::Geometry::packed(32, 32, fb::Format::Argb8888).unwrap(),
        plane.data,
    ));
    layer.dst = Rect::new(20, 25, 32, 32);
    dpp.submit(&input, &Input::linear(&layer)).unwrap();
    let back = Window::new(0, Source::Color(0xff00_00ff), cfg.timing.bounds());
    let top = Window {
        blend: Blend {
            alpha: Alpha::Coverage,
            opacity: 255,
        },
        ..Window::new(4, Source::Channel(8), layer.dst)
    };
    s.run(mixer.commit(&s, &Frame::new(&[back, top]))).unwrap();
    input.with_device(|d, _| d.trigger());
    let sample = |x, y| {
        s.with_device(|display, _| {
            display.sample(x, y, |id, sx, sy| {
                assert_eq!(id, 8);
                input.with_device(|d, cx| d.sample(cx, sx, sy).unwrap())
            })
        })
    };
    assert_eq!(sample(19, 25), 0xff);
    assert_eq!(sample(20, 25), 0xff);
    assert_eq!(sample(23, 25), 0x0080_007f);
    input.with_device(|d, _| d.complete());
    input.run(dpp.finish(&input)).unwrap();
    s.run(mixer.wait_frame(&s)).unwrap();
    s.run(mixer.commit(&s, &Frame::new(&[back]))).unwrap();
    assert_eq!(sample(23, 25), 0xff);
    input.run(dpp.stop(&input)).unwrap();
    s.run(mixer.stop(&s)).unwrap();
}
