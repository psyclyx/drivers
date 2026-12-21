//! One mapped, corrected frame consumed by the standalone composer.
use blit::{Address, Engine, Storage};
use exynos_g2d as g2d;
use exynos_g2d_model::{Model as Composer, Power};
use exynos_gdc::{
    Config, Controller, Format, Grid, Image, Job, POINTS, Pixel, Revision, Warp, regs,
};
use exynos_gdc_model::{Model, ModelConfig};
use hw::{DmaBuffer, Instant, Window};
use sim::{Ctx, DMA_BASE, Device, Sim, Width};

const SECOND: usize = 65536;
struct Pipeline {
    warp: Model,
    compose: Composer,
}
impl Device for Pipeline {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, width: Width) -> u64 {
        if off >= SECOND {
            self.compose.mmio_read(cx, off - SECOND, width)
        } else {
            self.warp.mmio_read(cx, off, width)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, width: Width, v: u64) {
        if off >= SECOND {
            self.compose.mmio_write(cx, off - SECOND, width, v);
        } else {
            self.warp.mmio_write(cx, off, width, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.warp
            .tick(cx)
            .into_iter()
            .chain(self.compose.tick(cx))
            .min()
    }
    fn irq_asserted(&self) -> bool {
        self.warp.irq_asserted() || self.compose.irq_asserted()
    }
}
#[test]
fn corrected_frame_handoff_in_device_memory() {
    let rev = Revision::V1011;
    let s = Sim::new(
        Pipeline {
            warp: Model::new(ModelConfig::new(rev)),
            compose: Composer::new(exynos_g2d_model::ModelConfig::default()),
        },
        DMA_BASE,
    );
    let buffers = [s.alloc(9216, 64), s.alloc(9216, 64)];
    let loader = s.alloc(regs::LOADER_BYTES, 64);
    s.with_device(|p, _| {
        p.warp.map(&buffers).unwrap();
        p.warp.map_loader(&loader);
    });
    let mut c = Controller::new(s.mmio(), Config::new(rev), buffers, Some((loader, 0))).unwrap();
    s.run(c.start(&s)).unwrap();
    let mut pixels = vec![128; 9216];
    for row in pixels[..6144].as_chunks_mut::<96>().0 {
        row[..48].fill(16);
        row[48..].fill(235);
    }
    c.buffers().write(Address::base(0), &pixels).unwrap();
    let src = Image::new(Format::new(Pixel::Nv12), 96, 64, Storage::one(0));
    let out = Image::new(Format::new(Pixel::Nv21), 96, 64, Storage::one(1));
    let grid = Grid {
        horizontal: &[512; POINTS],
        ..Grid::IDENTITY
    };
    let t = c
        .submit(&s, Job::new(123, src, out, Warp::Input(grid)))
        .unwrap();
    assert_eq!(s.run(c.wait(&s)).unwrap().ticket, t);
    s.run(c.stop(&s)).unwrap();
    let ([_, frame], _) = c.into_buffers();
    let converted = s.alloc(96 * 64 * 4, 64);
    let commands = s.alloc(g2d::regs::BYTES, 64);
    s.with_device(|p, _| {
        p.compose.map(&frame).unwrap();
        p.compose.map(&converted).unwrap();
        p.compose.lists(&commands).unwrap();
    });
    let mut composer = g2d::Controller::<_, _, 2, 1>::new(
        Window::new(s.mmio(), SECOND),
        g2d::Config::new(g2d::Family::Zuma),
        [frame, converted],
        commands,
    )
    .unwrap();
    let mut power = Power::default();
    s.run(composer.start(&s, &mut power)).unwrap();
    let yuv = g2d::Image::new(
        g2d::Format::linear(g2d::Pixel::Nv21),
        96,
        64,
        Storage::one(0),
    );
    let rgb = g2d::Image::new(
        g2d::Format::linear(g2d::Pixel::Abgr8888),
        96,
        64,
        Storage::one(1),
    );
    let layers = [g2d::Layer::image(yuv, rgb.crop)];
    s.run(composer.run(&s, &mut power, &g2d::Job::new(rgb, &layers, 30)))
        .unwrap();
    s.run(composer.stop(&s, &mut power)).unwrap();
    let ([_, result], _) = composer.into_buffers();
    s.with_device(|p, _| assert_eq!(p.compose.errors(), &[] as &[&str]));
    for x in [0, 45, 46, 47, 95] {
        let channels = result.read_u32_le(x * 4).to_le_bytes();
        assert_eq!(channels[3], 255);
        for sample in &channels[..3] {
            if x < 46 {
                assert!(*sample <= 18, "x {x} = {channels:?}");
            } else {
                assert!(*sample >= 233, "x {x} = {channels:?}");
            }
        }
    }
}
