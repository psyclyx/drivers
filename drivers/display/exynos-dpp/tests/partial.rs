//! Crop register alignment, reflected edge pixels and overlap masks.
mod common;
use common::{rgb, world, yuv};
use exynos_dpp::{Channel, Error, Frame, Invalid, Unsupported};
use hw::DmaBuffer;
use scanout::{Plane, Rect};

const VIDEO: Channel = Channel::Video(2);
#[test]
fn reflected_memory() {
    let (s, mut c) = world(VIDEO);
    let mut image = s.alloc(64 * 64 * 4, 64);
    let dirty = Rect::new(16, 40, 48, 32);
    for flip_x in [false, true] {
        for flip_y in [false, true] {
            let mut layer = rgb();
            let value = 0xffab_9321;
            let x = if flip_x { 59 } else { 4 };
            let y = if flip_y { 47 } else { 16 };
            image.write_u32_le((x + y * 64) * 4, value);
            layer.image.planes[0] = Plane::prepare(&image, 0, 64 * 64 * 4, 256).unwrap();
            layer.src = Rect::new(4, 8, 56, 48);
            layer.dst = Rect::new(24, 32, 56, 48);
            layer.transform.reflect_x = flip_x;
            layer.transform.reflect_y = flip_y;
            let crop = Frame::linear(&layer)
                .partial(VIDEO, dirty)
                .unwrap()
                .unwrap();
            let frame = crop.frame();
            assert_eq!(frame.layer.dst, Rect::new(8, 0, 40, 32));
            let sx = if flip_x { 20 } else { 4 };
            assert_eq!(frame.layer.src, Rect::new(sx, 16, 40, 32));
            c.submit(&s, &frame).unwrap();
            s.with_device(|d, cx| {
                d.trigger();
                assert_eq!(d.sample(cx, 0, 0), Some(value));
                assert_eq!(d.sample(cx, 40, 0), None);
                d.complete();
            });
            s.run(c.finish(&s)).unwrap();
            image.write_u32_le((x + y * 64) * 4, 0);
        }
    }
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn hidden_and_occluded() {
    let layer = rgb();
    let mut f = Frame::linear(&layer);
    f.block = Some(Rect::new(20, 20, 16, 16));
    assert!(
        f.partial(VIDEO, Rect::new(100, 0, 32, 32))
            .unwrap()
            .is_none()
    );
    let crop = f
        .partial(VIDEO, Rect::new(24, 16, 24, 24))
        .unwrap()
        .unwrap();
    assert_eq!(crop.frame().block, Some(Rect::new(0, 4, 12, 16)));
    let sliver = f
        .partial(VIDEO, Rect::new(34, 16, 24, 24))
        .unwrap()
        .unwrap();
    assert_eq!(sliver.frame().block, None);
    assert_eq!(
        f.partial(VIDEO, Rect::new(-1, 0, 33, 32)).unwrap_err(),
        Error::Invalid(Invalid::Config)
    );
}

#[test]
fn use_full_frame() {
    let mut layer = yuv();
    let rejected = |layer: &scanout::Layer, r| Frame::linear(layer).partial(VIDEO, r).unwrap_err();
    let r = Rect::new(0, 0, 64, 32);
    assert_eq!(
        rejected(&layer, Rect::new(0, 0, 64, 20)),
        Error::Invalid(Invalid::Size)
    );
    assert_eq!(
        rejected(&layer, Rect::new(0, 1, 64, 32)),
        Error::Invalid(Invalid::Layer(scanout::Invalid::Chroma))
    );
    layer.transform.rotate = true;
    assert_eq!(
        rejected(&layer, r),
        Error::Unsupported(Unsupported::Transform)
    );
    layer.transform.rotate = false;
    layer.dst = Rect::from_size(64, 64);
    assert_eq!(
        rejected(&layer, r),
        Error::Unsupported(Unsupported::Transform)
    );
}
