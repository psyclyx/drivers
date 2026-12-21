//! Synthetic composition of the independently selected RGBP and MCSC
//! register profiles. The high-frequency DMA writer and reader share
//! one leased mapping while the main live path traverses MCFP and YUVP.
mod common;
use blit::{Address, Engine, Rect, Storage};
use common::fast;
use exynos_be::{self as be, Block, Input, Job, Layout, Output, Size, Stage, mcfp, rgbp, yuvp};
use exynos_be_model::{Live, Model as Processor, ModelConfig};
use exynos_mcsc::{self as mcsc, Compatible, events};
use exynos_mcsc_model::{Model as Scaler, ModelConfig as ScalerConfig};
use hw::{BusAddr, DmaBuffer, Instant, Window, time::us};
use pablo_votf::{self as ring, Endpoint, Module, Node, Route, Service, regs::APERTURE};
use pablo_votf_model::{Fault, Model as Fabric, ModelConfig as FabricConfig};
use probe::metrics::Counters;
use sim::{Ctx, Device, Sim, SimDma, Width};

const BLOCKS: [Block; 3] = [Block::Rgbp, Block::Mcfp, Block::Yuvp];
const ROUTE: Route = Route::new(Endpoint::new(0x1234, 1), Endpoint::new(0x5200, 2));
const MODULES: [Module; 2] = [Module::Server2x2, Module::Server0x4];

struct Pipe {
    blocks: [Processor; 3],
    scaler: Scaler,
    fabric: Fabric,
    pending: Option<Live>,
}

impl Pipe {
    fn window(&mut self, offset: usize) -> (&mut dyn Device, usize) {
        match offset / APERTURE {
            i @ 0..=2 => (&mut self.blocks[i], offset % APERTURE),
            3 => (&mut self.scaler, offset % APERTURE),
            _ => (&mut self.fabric, offset - 4 * APERTURE),
        }
    }
}
impl Device for Pipe {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        let (device, offset) = self.window(off);
        device.mmio_read(cx, offset, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, val: u64) {
        let (device, offset) = self.window(off);
        device.mmio_write(cx, offset, w, val);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let mut next = None;
        for i in 0..3 {
            next = next.into_iter().chain(self.blocks[i].tick(cx)).min();
            if let Some(frame) = self.blocks[i].take_output() {
                if i == 0 {
                    self.fabric
                        .transmit(cx, ROUTE.source, frame.detail_lines)
                        .unwrap();
                }
                if i == 2 {
                    self.pending = Some(frame);
                } else {
                    self.blocks[i + 1]
                        .feed(frame.width, frame.height, &frame.pixels)
                        .unwrap();
                }
            }
        }
        let tokens = self.fabric.tick(cx);
        // Hold the low-frequency image until the virtual service
        // has supplied the corresponding high-frequency row credits.
        if let Some(delivery) = self.fabric.done().first()
            && let Some(frame) = self.pending.take()
        {
            self.scaler
                .feed_with_lines(frame.width, frame.height, &frame.pixels, delivery.received)
                .unwrap();
        }
        next.into_iter()
            .chain(tokens)
            .chain(self.scaler.tick(cx))
            .min()
    }
    fn irq_asserted(&self) -> bool {
        self.blocks.iter().any(Device::irq_asserted) || self.scaler.irq_asserted()
    }
}

fn world(map: Compatible) -> Sim<Pipe> {
    let mut cfg = ScalerConfig::default();
    cfg.queue.version = map.version;
    Sim::new(
        Pipe {
            blocks: BLOCKS.map(|block| {
                Processor::new(ModelConfig {
                    interrupts: Layout::Lwis,
                    ..ModelConfig::new(block)
                })
            }),
            scaler: Scaler::with_interrupts(cfg, map.interrupts),
            fabric: Fabric::new(FabricConfig::new(MODULES)),
            pending: None,
        },
        BusAddr(0x3200_0000),
    )
}

fn config(block: Block) -> be::Config {
    be::Config {
        interrupts: Layout::Lwis,
        ..common::cfg(block)
    }
}

fn produce(s: &Sim<Pipe>, view: hw::dma::View<'_, SimDma<Pipe>>, shape: be::Detail) {
    assert_eq!(view.len(), shape.bytes() as usize);
    s.with_device(|p, _| p.blocks[0].map(core::slice::from_ref(&view)).unwrap());
    let mut rgb = be::Controller::new(s.mmio(), config(Block::Rgbp), [view], None).unwrap();
    s.run(rgb.start(s)).unwrap();
    let frame = rgbp::Frame {
        target: common::square(),
        detail: Some(Address::base(0)),
        ..rgbp::Frame::new(Size::new(32, 32).unwrap(), rgbp::Order::Rggb, Output::Live)
    };
    assert_eq!(frame.detail_shape().unwrap(), Some(shape));
    rgb.submit(s, Job::new(91, Stage::Rgbp(&frame))).unwrap();
    let mosaic =
        core::array::from_fn::<_, 1024, _>(|i| (40 + 2 * ((i / 32) + (i % 32)) as u16) * 257);
    s.with_device(|p, _| p.blocks[0].feed_bayer(32, 32, &mosaic).unwrap());
    assert_eq!(s.run(rgb.wait(s)).unwrap().id, 91);
    s.run(rgb.stop(s)).unwrap();
}

fn pipeline(stall: bool) {
    let map = Compatible {
        interrupts: events::Layout::WithImageReader,
        ..Compatible::V11
    };
    let s = world(map);
    let window = |i: usize| Window::new(s.mmio(), i * APERTURE);
    let nodes = [
        Node::new(ROUTE.source.ip, MODULES[0]),
        Node::new(ROUTE.destination.ip, MODULES[1]),
    ];
    let mut router =
        ring::Controller::new([window(4), window(5)], ring::Config::new(nodes)).unwrap();
    let shape = be::Detail::new([16, 16], [32, 32]).unwrap();
    s.run(router.start(&s)).unwrap();
    router.connect(&s, Service::lines(ROUTE, 32)).unwrap();
    if stall {
        s.with_device(|p, _| p.fabric.inject(Fault::Stall));
    }

    let storage = [s.alloc(1024, 64), s.alloc(1088, 64)];
    let shared = storage[1].bus_addr().offset(32);
    s.with_device(|p, _| p.scaler.map(&storage).unwrap());
    let mut scaler = mcsc::Controller::with_compatible_map(
        window(3),
        mcsc::Config { timeouts: fast() },
        map,
        storage,
        None,
    )
    .unwrap();
    let downstream = |i: usize| {
        be::Controller::<_, SimDma<Pipe>, 0>::new(window(i), config(BLOCKS[i]), [], None).unwrap()
    };
    let mut temporal = downstream(1);
    let mut yuv = downstream(2);
    s.run(scaler.start(&s)).unwrap();
    s.run(yuv.start(&s)).unwrap();
    s.run(temporal.start(&s)).unwrap();

    let mark = s.records().len();
    let plane = [Storage::one(0)];
    let output = mcsc::Output::new(
        0,
        Rect::from_size(32, 32),
        32,
        32,
        mcsc::Format::new(mcsc::Pixel::Gray8),
        &plane,
    );
    let image = scaler
        .submit(
            &s,
            mcsc::Job {
                id: 91,
                input: mcsc::Input::recompose(shape, Address::new(1, 32), 1024),
                outputs: &[output],
            },
        )
        .unwrap();
    let frame = yuvp::Frame::new(common::square(), Input::Live, Output::Live);
    yuv.submit(&s, Job::new(91, Stage::Yuvp(&frame))).unwrap();
    let mixer = mcfp::Frame::new(common::square(), Input::Live);
    temporal
        .submit(&s, Job::new(91, Stage::Mcfp(&mixer)))
        .unwrap();
    let plane = scaler.detail_input(image).unwrap();
    assert_eq!(plane.bus_addr(), shared);
    produce(&s, plane, shape);
    assert_eq!(s.run(temporal.wait(&s)).unwrap().id, 91);
    assert_eq!(s.run(yuv.wait(&s)).unwrap().id, 91);

    if stall {
        assert_eq!(s.run_within(us(75), scaler.wait(&s)), None);
        assert!(scaler.active(image));
        assert_eq!(scaler.buffers().busy(), 3);
        s.with_device(|p, cx| {
            assert!(p.pending.is_some());
            assert_eq!(p.fabric.done(), &[]);
            p.fabric.inject(Fault::Clear);
            cx.wake_at(cx.now());
        });
    }
    let frame = s.run(scaler.wait(&s)).unwrap();
    assert_eq!(frame.ticket, image);
    let events = map.interrupts.decode(frame.events);
    assert!(events.djag && events.high_frequency && events.dma == 1);
    let counters = Counters::<16>::of(&s.records()[mark..]);
    assert_eq!((counters.dma_reads, counters.dma_writes), (0, 0));
    s.with_device(|p, _| {
        let delivery = p.fabric.done()[0];
        assert_eq!(delivery.route, ROUTE);
        assert_eq!(
            (delivery.sent, delivery.received, delivery.tokens),
            (32, 32, 32)
        );
        assert_eq!(p.scaler.error(), None);
        assert!(p.blocks.iter().all(|p| p.error().is_none()));
    });

    // A linear gray ramp survives interpolation in the interior. At
    // odd columns or rows the reduced image alone differs by 2 or 4.
    let mut pixels = [0; 1024];
    scaler
        .buffers()
        .read(Address::base(0), &mut pixels)
        .unwrap();
    for row in 3..29 {
        for col in 3..29 {
            assert_eq!(
                pixels[row * 32 + col],
                40 + 2 * (row + col) as u8,
                "({col},{row})"
            );
        }
    }
    s.run(temporal.stop(&s)).unwrap();
    s.run(yuv.stop(&s)).unwrap();
    s.run(scaler.stop(&s)).unwrap();
    s.run(router.disconnect(&s, ROUTE)).unwrap();
    s.run(router.stop(&s)).unwrap();
}

#[test]
fn virtual_detail_plane_recombines_with_live_back_end() {
    pipeline(false);
}
#[test]
fn late_row_credits_hold_both_reader_and_writer_ranges() {
    pipeline(true);
}
