//! One simulated DMA bus shared by the writeback and display engines.
use blit::Storage;
use hw::{BusAddr, DmaBuffer, Instant, Segment, Window};
use qcom_rotator::{Config, Controller, Format, Image, Interface, Job, Mode, Modifier, Pixel};
use qcom_rotator_model::{Model, ModelConfig, Power, VBIF_BASE};
use qcom_sde::{Footprint, Frame, Layout, Memory, Packing, Pipe, Plane};
use qcom_sde_model::{Display, bind};
use scanout::Layer;
use sim::{Ctx, DMA_BASE, Device, Sim, Width};

const DISPLAY: usize = 2 << 20;
struct Pipeline {
    rot: Model,
    out: Display,
}
impl Device for Pipeline {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if off >= DISPLAY {
            self.out.mmio_read(cx, off - DISPLAY, w)
        } else {
            self.rot.mmio_read(cx, off, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if off >= DISPLAY {
            self.out.mmio_write(cx, off - DISPLAY, w, v);
        } else {
            self.rot.mmio_write(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.rot.tick(cx).into_iter().chain(self.out.tick(cx)).min()
    }
    fn irq_asserted(&self) -> bool {
        self.rot.irq_asserted() || self.out.irq_asserted()
    }
}

fn rotation() -> Job {
    let mut job = Job::new(
        Image::new(Format::linear(Pixel::Argb8888), 3, 2, Storage::one(0)),
        Image::new(Format::linear(Pixel::Abgr8888), 2, 3, Storage::one(1)),
        30,
    );
    job.transform.rotate = true;
    job
}
fn check_pixels(sim: &Sim<Pipeline>) {
    sim.with_device(|pipe, cx| {
        assert_eq!(pipe.rot.errors(), &[] as &[&str]);
        for row in 0..3 {
            assert_eq!(pipe.out.sample(cx, 0, row), Some(0xab_cd00 + 3 + row));
            assert_eq!(pipe.out.sample(cx, 1, row), Some(0xab_cd00 + row));
        }
    });
    sim.with_device(|pipe, _| assert_eq!(pipe.out.violations(), []));
}
#[test]
fn rotated_dma_passes_to_the_live_mixer() {
    let sim = Sim::new(
        Pipeline {
            rot: Model::new(ModelConfig::default()),
            out: Display::default(),
        },
        DMA_BASE,
    );
    let mut src = sim.alloc(64, 64);
    let dst = sim.alloc(64, 64);
    for n in 0..6 {
        src.write_u32_le(n * 4, 0xffab_cd00 | n as u32);
    }
    sim.with_device(|pipe, _| {
        pipe.rot.map(&src).unwrap();
        pipe.rot.map(&dst).unwrap();
    });
    let cfg = Config::new(Mode::RegisterDma, Interface::new(2, 4));
    let mut rot = Controller::new(
        sim.mmio(),
        Window::new(sim.mmio(), VBIF_BASE),
        cfg,
        [src, dst],
        None,
    )
    .unwrap();
    let mut power = Power::default();
    let caps = sim.run(rot.start(&sim, &mut power)).unwrap();
    assert!(caps.counters());
    let job = rotation();
    sim.run(rot.run(&sim, &mut power, &job)).unwrap();
    sim.run(rot.stop(&sim, &mut power)).unwrap();
    let ([_, dst], _) = rot.into_buffers();
    let mapped = scanout::Plane::prepare(&dst, 0, 24, 8).unwrap();
    let image = job.destination.format.scanout(2, 3, mapped.data).unwrap();
    let layer = Layer::full(image);
    let planes = [Plane::new(Pipe::Vig, &layer, 0)];
    let frame = Frame {
        planes: &planes,
        ..Frame::BLACK
    };
    let cfg = qcom_sde::Config::new(dsi_model::LINK, 0);
    let mut ctl = bind(Window::new(sim.mmio(), DISPLAY), cfg).unwrap();
    sim.run(ctl.reset(&sim)).unwrap();
    ctl.configure(&sim).unwrap();
    sim.run(ctl.commit(&sim, &frame)).unwrap();
    check_pixels(&sim);
    sim.run(ctl.stop(&sim)).unwrap();
    mapped.complete(&dst).unwrap();
}
#[test]
fn common_surface_layouts_agree_for_both_engines() {
    let base = BusAddr(0x1000_0000);
    let mut count = 0;
    for pixel in Pixel::ALL {
        for modifier in Modifier::ALL {
            let order = Format::new(pixel, modifier);
            if !order.valid() {
                continue;
            }
            let layout = match (pixel, modifier) {
                (Pixel::Tp10, Modifier::Ubwc) => Layout::Tp10,
                (_, Modifier::Ubwc) => Layout::Ubwc,
                (_, Modifier::Tiled) => Layout::Tiled,
                _ => Layout::Linear,
            };
            let desc = order.layout(646, 482).unwrap();
            let region = Segment::new(base, desc.total);
            let Ok(image) = order.scanout(646, 482, region) else {
                continue;
            };
            let Ok(pack) = Packing::calculate(image.format, layout) else {
                continue;
            };
            let regs = Memory::calculate(&image, layout).unwrap();
            let own = desc.packed(region).unwrap();
            assert_eq!(
                regs.addresses,
                own.segments.map(|s| s.addr.0 as u32),
                "{order:?}"
            );
            let pitch = desc.pitch;
            assert_eq!(
                regs.strides,
                [pitch[0] | pitch[1] << 16, pitch[2] | pitch[3] << 16]
            );
            if layout != Layout::Linear {
                let expected = Footprint::calculate(image.format, layout, 646, 482).unwrap();
                assert_eq!(expected.total, desc.total);
                assert_eq!(expected.bytes, desc.bytes);
            }
            assert_eq!(
                pack.unpack,
                order.packing(false).unwrap().pattern,
                "{order:?}"
            );
            count += 1;
        }
    }
    assert!(count >= 40, "{count} common formats");
}

#[path = "scanout/protected.rs"]
mod protected;
