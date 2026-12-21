//! Two MCSC luma crops passed as DMA allocations to LME without copying.
use blit::{Address, Engine, Rect, Storage};
use exynos_lme::{self as lme, Metrics, Vector};
use exynos_lme_model::{Model as Motion, ModelConfig, Power};
use exynos_mcsc::{self as mc, Format, Input, Output, Pixel, Source};
use exynos_mcsc_model::Model as Scaler;
use hw::{Instant, Window};
use probe::metrics::Counters;
use sim::{Ctx, DMA_BASE, Device, Sim, Width};

const MOTION: usize = 65536;
struct Pair {
    scaler: Scaler,
    motion: Motion,
}
impl Device for Pair {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if off >= MOTION {
            self.motion.mmio_read(cx, off - MOTION, w)
        } else {
            self.scaler.mmio_read(cx, off, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if off >= MOTION {
            self.motion.mmio_write(cx, off - MOTION, w, v);
        } else {
            self.scaler.mmio_write(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.scaler
            .tick(cx)
            .into_iter()
            .chain(self.motion.tick(cx))
            .min()
    }
    fn irq_asserted(&self) -> bool {
        self.scaler.irq_asserted() || self.motion.irq_asserted()
    }
}

#[test]
fn two_crops_from_one_frame() {
    let devices = Pair {
        scaler: Scaler::new(exynos_mcsc_model::ModelConfig::default()),
        motion: Motion::new(ModelConfig {
            radius: 2,
            ..ModelConfig::default()
        }),
    };
    let s = Sim::new(devices, DMA_BASE);
    let frames = [s.alloc(1024, 64), s.alloc(1024, 64)];
    s.with_device(|p, _| p.scaler.map(&frames).unwrap());
    let mut scale = mc::Controller::new(s.mmio(), mc::Config::LINUX, frames, None).unwrap();
    s.run(scale.start(&s)).unwrap();
    let stores = [[Storage::one(0)], [Storage::one(1)]];
    let format = Format::new(Pixel::Gray8);
    let outputs = [
        Output::new(0, Rect::new(0, 0, 32, 32), 32, 32, format, &stores[0]),
        Output::new(1, Rect::new(2, 0, 32, 32), 32, 32, format, &stores[1]),
    ];
    let image = mc::Job {
        id: 24,
        input: Input {
            source: Source::Incrementing(7),
            ..Input::new(48, 32)
        },
        outputs: &outputs,
    };
    scale.submit(&s, image).unwrap();
    assert_eq!(s.run(scale.wait(&s)).unwrap().id, 24);
    s.run(scale.stop(&s)).unwrap();
    let ([previous, current], _) = scale.into_buffers();
    let surfaces = [
        previous,
        current,
        s.alloc(128, 64),
        s.alloc(64, 64),
        s.alloc(64, 64),
        s.alloc(64, 64),
    ];
    s.with_device(|p, _| {
        assert_eq!(p.scaler.error(), None);
        p.motion.map(&surfaces).unwrap();
    });
    let mut track =
        lme::Controller::new(Window::new(s.mmio(), MOTION), lme::Config::LINUX, surfaces).unwrap();
    let mut power = Power::default();
    s.run(track.start(&s, &mut power)).unwrap();
    let mut job = lme::Job::new(32, 32);
    job.tuning.metrics = Metrics::SAD;
    track.submit(&s, job).unwrap();
    s.run(track.wait(&s)).unwrap();
    let ops = Counters::<8>::of(&s.records());
    assert_eq!((ops.dma_reads, ops.dma_writes), (0, 0));
    let mut vectors = [0; 128];
    let mut residuals = [0; 64];
    track
        .buffers()
        .read(Address::base(2), &mut vectors)
        .unwrap();
    track
        .buffers()
        .read(Address::base(3), &mut residuals)
        .unwrap();
    // The rightmost block is partly outside the previous crop.
    for (i, bytes) in vectors.as_chunks::<4>().0.iter().enumerate() {
        if i % 4 == 3 {
            assert_ne!(&residuals[2 * i..2 * i + 2], &[0; 2]);
        } else {
            assert_eq!(Vector::from_bytes(*bytes), Vector { x: 2, y: 0 });
            assert_eq!(&residuals[2 * i..2 * i + 2], &[0; 2]);
        }
    }
    s.run(track.stop(&s, &mut power)).unwrap();
}
