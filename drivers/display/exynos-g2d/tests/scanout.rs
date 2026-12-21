//! A shared DMA bus and format cross-checks across three independent engines.
use blit::{Access, Rect, Storage};
use exynos_dpp::{Channel, Frame, Layout, Plan};
use exynos_dpp_model::{Engine, bind};
use exynos_g2d::{
    Config, Controller, Family, Format, Image, Job, Layer, Modifier, Pixel, Sbwc, regs,
};
use exynos_g2d_model::{Model, ModelConfig, Power};
use exynos_mfc as mfc;
use hw::{BusAddr, Instant, Segment, Window};
use scanout::{Layer as ScanLayer, Plane};
use sim::{Ctx, DMA_BASE, Device, Sim, Width};

const DISPLAY: usize = 1 << 16;
struct Pipeline {
    g2d: Model,
    out: Engine,
}
impl Device for Pipeline {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if off >= DISPLAY {
            self.out.mmio_read(cx, off - DISPLAY, w)
        } else {
            self.g2d.mmio_read(cx, off, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if off >= DISPLAY {
            self.out.mmio_write(cx, off - DISPLAY, w, v);
        } else {
            self.g2d.mmio_write(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.g2d.tick(cx).into_iter().chain(self.out.tick(cx)).min()
    }
    fn irq_asserted(&self) -> bool {
        self.g2d.irq_asserted() || self.out.irq_asserted()
    }
}

#[test]
fn composition_is_read_from_dma_by_the_display_controller() {
    let s = Sim::new(
        Pipeline {
            g2d: Model::new(ModelConfig::default()),
            out: Engine::default(),
        },
        DMA_BASE,
    );
    let dst = s.alloc(1024, 128);
    let commands = s.alloc(regs::BYTES, 64);
    s.with_device(|p, _| {
        p.g2d.map(&dst).unwrap();
        p.g2d.lists(&commands).unwrap();
    });
    let cfg = Config::new(Family::Zuma);
    let mut c = Controller::<_, _, 1, 1>::new(s.mmio(), cfg, [dst], commands).unwrap();
    let mut power = Power::default();
    s.run(c.start(&s, &mut power)).unwrap();
    let format = Format::linear(Pixel::Abgr8888);
    let target = Image::new(format, 16, 16, Storage::one(0));
    let layers = [
        Layer::solid(0xff14_23bd, Rect::from_size(16, 16)),
        Layer::solid(0xff86_3016, Rect::new(1, 5, 7, 4)),
    ];
    let job = Job::new(target, &layers, 60);
    s.run(c.run(&s, &mut power, &job)).unwrap();
    s.run(c.stop(&s, &mut power)).unwrap();
    let ([dst], _) = c.into_buffers();
    let mapped = Plane::prepare(&dst, 0, 1024, 64).unwrap();
    let image = format.scanout(cfg.family, 16, 16, mapped.data).unwrap();
    let layer = ScanLayer::full(image);
    let mut dpp = bind(
        Window::new(s.mmio(), DISPLAY),
        exynos_dpp::Config::new(Channel::Graphics(0)),
    )
    .unwrap();
    s.run(dpp.configure(&s)).unwrap();
    dpp.submit(&s, &Frame::linear(&layer)).unwrap();
    s.with_device(|p, cx| {
        assert_eq!(p.g2d.errors(), &[] as &[&str]);
        p.out.trigger();
        for (x, y, value) in [
            (0, 0, 0xff14_23bd),
            (8, 7, 0xff14_23bd),
            (1, 5, 0xff86_3016),
            (7, 8, 0xff86_3016),
            (4, 9, 0xff14_23bd),
        ] {
            assert_eq!(p.out.sample(cx, x, y), Some(value));
        }
        p.out.complete();
    });
    s.run(dpp.finish(&s)).unwrap();
    s.run(dpp.stop(&s)).unwrap();
    mapped.complete(&dst).unwrap();
}

#[test]
fn all_common_linear_writeback_layouts_match_the_display_reader() {
    let mut described = 0;
    let mut accepted = 0;
    for pixel in Pixel::ALL {
        let format = Format::linear(pixel);
        let layout = format
            .layout(Family::Zuma, Access::Write, 646, 482)
            .unwrap();
        let region = Segment::new(DMA_BASE, layout.total);
        let Ok(image) = format.scanout(Family::Zuma, 646, 482, region) else {
            continue;
        };
        described += 1;
        image.check_linear(u64::from(u32::MAX)).unwrap();
        let layer = ScanLayer::full(image);
        let Ok(plan) = Plan::calculate(Channel::Video(0), &Frame::linear(&layer)) else {
            continue;
        };
        accepted += 1;
        let own = layout.packed(region).unwrap();
        assert_eq!(
            plan.address,
            own.segments.map(|s| s.addr.0 as u32),
            "{pixel:?}"
        );
        assert_eq!(plan.width, 646);
        let short = Segment::new(DMA_BASE, layout.total - 1);
        assert!(format.scanout(Family::Zuma, 646, 482, short).is_err());
    }
    assert_eq!((described, accepted), (18, 12));
    for modifier in [
        Modifier::Sbwc(Sbwc::Lossless),
        Modifier::Afbc(exynos_g2d::Block::Square),
        Modifier::UOrder,
    ] {
        assert!(
            Format::new(Pixel::Nv12, modifier)
                .scanout(Family::Zuma, 128, 64, Segment::new(DMA_BASE, 0x8000))
                .is_err()
        );
    }
}
fn codec(w: u32, h: u32, pixel: mfc::Pixel) -> mfc::Surface {
    let mut format = mfc::Format::new(pixel, 64);
    format.packing = mfc::Packing::Single;
    mfc::Surface::new(
        video::Size::new(w, h).unwrap(),
        format,
        video::Direction::Decode,
        mfc::Minimum::default(),
    )
    .unwrap()
}
#[test]
fn single_plane_codec_padding_and_display_pitch_survive_a_partial_bottom_row() {
    let (w, h) = (1920, 1080);
    let format = Format::new(Pixel::Nv12, Modifier::Mfc);
    let l = format.layout(Family::Gs201, Access::Read, w, h).unwrap();
    let nv12 = codec(w, h, mfc::Pixel::Nv12);
    assert_eq!(nv12.bytes(), l.total);
    assert_eq!(nv12.planes()[1].offset, l.offsets[1]);
    let mapping = Segment::new(DMA_BASE, l.total);
    let image = format.scanout(Family::Gs201, w, h, mapping).unwrap();
    let layer = ScanLayer::full(image);
    let plan = Plan::calculate(Channel::Video(0), &Frame::linear(&layer)).unwrap();
    let memory = nv12.addresses(mapping).unwrap();
    assert_eq!(plan.address[..2], memory.data[..2]);
    assert_eq!(plan.width, nv12.planes()[0].stride);
}
#[test]
fn lossless_sbwc_payloads_and_headers_agree_in_all_three_register_orders() {
    for w in [128, 1056, 1920] {
        let h = 1088;
        let format = Format::new(Pixel::Nv12, Modifier::Sbwc(Sbwc::Lossless));
        let l = format.layout(Family::Zuma, Access::Write, w, h).unwrap();
        let raw = codec(w, h, mfc::Pixel::Sbwc8);
        assert_eq!(raw.bytes(), l.total);
        let region = Segment::new(DMA_BASE, l.total);
        let own = l.packed(region).unwrap();
        let other = raw.addresses(region).unwrap();
        let mut planes = [Plane::EMPTY; 4];
        for (i, p) in raw.planes().iter().enumerate() {
            let j = 2 * i;
            assert_eq!([p.bytes, p.aux_bytes], l.bytes[j..j + 2]);
            assert_eq!([p.stride, p.aux_stride], l.pitch[j..j + 2]);
            assert_eq!(other.data[i], own.segments[j].addr.0 as u32);
            assert_eq!(other.auxiliary[i], own.segments[j + 1].addr.0 as u32);
            planes[i] = Plane::new(
                Segment::new(BusAddr(u64::from(other.data[i])), p.bytes + p.aux_bytes),
                w,
            );
        }
        let layer = ScanLayer::full(scanout::Image {
            width: w,
            height: h,
            format: scanout::Format::Nv12,
            planes,
        });
        let mut frame = Frame::linear(&layer);
        frame.layout = Layout::Sbwc(exynos_dpp::Sbwc {
            block: 4,
            lossy: false,
            align32: true,
        });
        let plan = Plan::calculate(Channel::Video(0), &frame).unwrap();
        let [yp, yh, cp, ch] = own.segments.map(|s| s.addr.0 as u32);
        assert_eq!(plan.address, [yh, yp, ch, cp]);
        assert_eq!(
            plan.stride,
            [l.pitch[0], l.pitch[2], l.pitch[1], l.pitch[3]]
        );
    }
}
#[test]
fn ten_bit_sbwc_variants_have_distinct_storage() {
    let (w, h) = (128, 64);
    let format = Format::new(Pixel::P010, Modifier::Sbwc(Sbwc::Lossless));
    let l = format.layout(Family::Zuma, Access::Read, w, h).unwrap();
    let raw = codec(w, h, mfc::Pixel::Sbwc10);
    assert_eq!(l.pitch[0], 4 * 160);
    assert_eq!(raw.planes()[0].stride, 4 * 192);
    assert!(l.total < raw.bytes());
    assert!(raw.addresses(Segment::new(DMA_BASE, l.total)).is_err());
}

#[test]
fn packed_afbc_writeback_and_display_bounds() {
    use exynos_g2d::Block;
    for block in [Block::Square, Block::Wide] {
        for (w, h) in [(64, 32), (128, 80), (640, 480), (1920, 1088)] {
            for pixel in [
                Pixel::Argb8888,
                Pixel::Abgr8888,
                Pixel::Xrgb8888,
                Pixel::Xbgr8888,
                Pixel::Rgb565,
                Pixel::Bgr565,
                Pixel::Nv12,
                Pixel::Nv21,
                Pixel::P010,
            ] {
                let format = Format::new(pixel, Modifier::Afbc(block));
                let packed = format.layout(Family::Zuma, Access::Write, w, h).unwrap();
                let mapping = Segment::new(DMA_BASE, packed.total);
                let (image, shape) = format.afbc_scanout(Family::Zuma, w, h, mapping).unwrap();
                assert_eq!(block.dimensions(), shape.dimensions());
                assert_eq!(image.planes[0].data, mapping);
                assert!(image.planes[1..].iter().all(|p| p.data.is_empty()));
                let check = |layer: &ScanLayer| {
                    Plan::calculate(
                        Channel::Video(0),
                        &Frame {
                            layout: Layout::Afbc(shape),
                            ..Frame::linear(layer)
                        },
                    )
                };
                let mut layer = ScanLayer::full(image);
                let plan = check(&layer).unwrap();
                assert_eq!(plan.address[0], DMA_BASE.0 as u32);
                assert_eq!(plan.address[1], plan.address[0]);
                assert_eq!(packed.bytes[0] + packed.bytes[1], mapping.len);
                layer.image.planes[0].data.len -= 1;
                let short = layer.image.planes[0].data;
                assert!(check(&layer).is_err());
                assert!(format.afbc_scanout(Family::Zuma, w, h, short).is_err());
            }
        }
    }
    let bad = Segment::new(BusAddr(1), 65536);
    assert!(
        Format::new(Pixel::P010, Modifier::Afbc(Block::Wide))
            .afbc_scanout(Family::Zuma, 64, 32, bad)
            .is_err()
    );
    assert!(
        Format::linear(Pixel::Nv12)
            .afbc_scanout(Family::Zuma, 64, 32, bad)
            .is_err()
    );
}
