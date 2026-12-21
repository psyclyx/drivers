//! Scan out a pixel, then retire the frame through its interrupt.
use exynos_dpp::{Channel, Config, Frame};
use exynos_dpp_model::{Engine, bind};
use hw::DmaBuffer;
use scanout::{Image, Layer, Plane};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Engine::default(), DMA_BASE);
    let mut data = s.alloc(4096, 64);
    data.write_u32_le(0, 0x1234_5678);
    let plane = Plane::prepare(&data, 0, 4096, 128).unwrap();
    let l = Layer::full(Image::rgb(
        fb::Geometry::packed(32, 32, fb::Format::Argb8888).unwrap(),
        plane.data,
    ));
    let mut c = bind(s.mmio(), Config::new(Channel::Graphics(0))).unwrap();
    s.run(c.configure(&s)).unwrap();
    c.submit(&s, &Frame::linear(&l)).unwrap();
    s.with_device(|d, cx| {
        d.trigger();
        assert_eq!(d.sample(cx, 0, 0), Some(0x1234_5678));
        d.complete();
    });
    assert!(c.on_irq(&s, c.irq_handle().take_irq().unwrap()).unwrap());
    s.run(c.stop(&s)).unwrap();
    println!("Exynos display DMA frame completed");
}
