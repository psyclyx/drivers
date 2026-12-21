//! Hardware-synchronized GDC writeback into a live MFC encoder slot.
use blit::Engine;
use exynos_gdc::{self as gdc, Revision};
use exynos_gdc_model::{Model as Grid, ModelConfig as GridConfig};
use exynos_mfc::{self as mfc, Request, encoder::Avc, wire};
use exynos_mfc_model::{MfcModel, ModelConfig, sequence};
use hw::{DmaBuffer, Instant, Window, dma::View};
use pablo_cmdq::dma;
use pablo_votf::{self as ring, Endpoint, Module, Node, Rate, Route, Service, regs::APERTURE};
use pablo_votf_model::{Model as Fabric, ModelConfig as FabricConfig};
use probe::metrics::Counters;
use sim::{Ctx, DMA_BASE, Device, Sim, SimDma, Width};
use video::{Port, Session, Size, Span, Tag};

const GRID: usize = 0x2_0000;
const FABRIC: usize = 0x4_0000;
const PRODUCER: u16 = 0x555a;
const CONSUMER: u16 = 0xbbba;
const REV: Revision = Revision::V11;

fn route(id: u8) -> Route {
    Route::new(Endpoint::new(PRODUCER, id), Endpoint::new(CONSUMER, id))
}
struct Pipe {
    codec: MfcModel,
    grid: Grid,
    fabric: Fabric,
    armed: bool,
    forwarded: bool,
}
impl Device for Pipe {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if off >= FABRIC {
            self.fabric.mmio_read(cx, off - FABRIC, w)
        } else if off >= GRID {
            self.grid.mmio_read(cx, off - GRID, w)
        } else {
            self.codec.mmio_read(cx, off, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if off >= FABRIC {
            self.fabric.mmio_write(cx, off - FABRIC, w, v);
        } else if off >= GRID {
            self.grid.mmio_write(cx, off - GRID, w, v);
        } else {
            self.codec.mmio_write(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let grid = self.grid.tick(cx);
        if self.armed && !self.forwarded && !self.grid.done().is_empty() {
            assert_eq!(self.grid.error(), None);
            assert_eq!(
                self.grid.word(gdc::regs::WRITE.at(1, dma::VOTF_EN.offset)),
                3
            );
            // This fixture emits one producer notification per plane after
            // writeback. The MFC programs two 32-line units for this frame.
            for id in 0..2 {
                self.fabric.transmit(cx, route(id).source, 1).unwrap();
            }
            self.forwarded = true;
        }
        let fabric = self.fabric.tick(cx);
        // Hold the firmware-side DMA fetch until both notifications arrive.
        let codec = if self.armed && self.fabric.done().len() != 2 {
            None
        } else {
            self.codec.tick(cx)
        };
        grid.into_iter().chain(fabric).chain(codec).min()
    }
    fn irq_asserted(&self) -> bool {
        self.grid.irq_asserted() || self.codec.irq_asserted()
    }
}
fn world(size: Size) -> Sim<Pipe> {
    Sim::new(
        Pipe {
            codec: MfcModel::new(ModelConfig {
                sequence: sequence(size),
                ..ModelConfig::default()
            }),
            grid: Grid::new(GridConfig::new(REV)),
            fabric: Fabric::new(FabricConfig::new([Module::Server2x2, Module::Server16x16])),
            armed: false,
            forwarded: false,
        },
        DMA_BASE,
    )
}

type Map = SimDma<Pipe>;
type Codec = mfc::Controller<'static, Window<sim::SimMmio<Pipe>>, Map, 1, 4>;
fn codec_dma(s: &Sim<Pipe>, bytes: usize) -> Map {
    let allocation = s.alloc(bytes, 4096);
    s.with_device(|p, _| p.codec.map(&allocation));
    allocation
}
fn encoder(s: &Sim<Pipe>, size: Size) -> (Codec, mfc::Id) {
    let maps = mfc::Buffers {
        firmware: codec_dma(s, wire::FIRMWARE_BYTES as usize),
        system: codec_dma(s, wire::SYSTEM_BYTES as usize),
        queue: None,
    };
    let mut cfg = mfc::Config::new(mfc::Features(0x7fff_ffff));
    cfg.frequency = 600_000;
    let link = mfc::Route::gdc(Window::new(s.mmio(), FABRIC + APERTURE), CONSUMER);
    let mut codec = Codec::new(Window::new(s.mmio(), 0), maps, cfg)
        .unwrap()
        .with_route(link)
        .unwrap();
    s.run(codec.start(s, &vec![0x71; wire::FIRMWARE_BYTES as usize]))
        .unwrap();
    let format = mfc::Format {
        packing: mfc::Packing::Single,
        ..mfc::Format::new(mfc::Pixel::Nv12, 64)
    };
    let settings = mfc::Coding::Avc(Avc {
        profile: 2,
        level: 41,
        ..Avc::default()
    });
    let mut encoder = mfc::Encoder::new(settings, size, format, video::Rate::new(30, 1).unwrap());
    encoder.feed = mfc::Feed::Gdc;
    let setup = mfc::Setup::Encode(encoder);
    let storage = mfc::Storage::new(
        codec_dma(s, wire::context_bytes(setup.mode()).unwrap() as usize),
        codec_dma(s, 131_072),
        codec_dma(s, 32768),
        codec_dma(s, 32768),
    );
    let id = codec
        .register(mfc::Instance::new(storage, setup, 64).unwrap())
        .unwrap();
    s.run(codec.execute(s, id, Request::Open)).unwrap();
    let output = codec
        .session(id)
        .unwrap()
        .frames(Port::Output)
        .reserve(Span::prefix(16384), Tag::default())
        .unwrap();
    let header = s
        .run(codec.execute(
            s,
            id,
            Request::Header {
                output: Some(output),
                offset: 0,
            },
        ))
        .unwrap();
    codec
        .session(id)
        .unwrap()
        .frames(Port::Output)
        .release(header.output.unwrap())
        .unwrap();
    s.run(codec.execute(s, id, Request::Init(None))).unwrap();
    (codec, id)
}
fn produce(s: &Sim<Pipe>, raw: &mut Map, destination: View<'_, Map>) {
    let inputs = [View::new(raw, 0, 16384).unwrap(), destination];
    s.with_device(|p, _| p.grid.map(&inputs).unwrap());
    let mut grid = gdc::Controller::new(
        Window::new(s.mmio(), GRID),
        gdc::Config::new(REV),
        inputs,
        None,
    )
    .unwrap();
    s.run(grid.start(s)).unwrap();
    let image = |n| {
        gdc::Image::new(
            gdc::Format::new(gdc::Pixel::Nv12),
            128,
            64,
            blit::Storage::one(n),
        )
    };
    let job = gdc::Job {
        destination: gdc::Target::Virtual(image(1)),
        ..gdc::Job::new(19, image(0), image(1), gdc::Warp::Bypass)
    };
    grid.submit(s, job).unwrap();
    assert_eq!(grid.buffers().busy(), 3);
    s.run(grid.wait(s)).unwrap();
    s.run(grid.stop(s)).unwrap();
}
#[test]
fn virtual_camera_to_codec_without_cpu_copy() {
    let size = Size::new(128, 64).unwrap();
    let s = world(size);
    let nodes = [Node {
        wrapper: true,
        ..Node::new(PRODUCER, Module::Server2x2)
    }];
    let mut router =
        ring::Controller::new([Window::new(s.mmio(), FABRIC)], ring::Config::new(nodes)).unwrap();
    s.run(router.start(&s)).unwrap();
    let (mut codec, id) = encoder(&s, size);
    let layout = codec.instance(id).unwrap().layout().unwrap().surface;
    assert_eq!(layout.planes()[1].offset, 8192);
    for channel in 0..2 {
        router
            .connect(&s, Service::output(route(channel), Rate::lines(1, 1)))
            .unwrap();
    }
    let input = codec
        .session(id)
        .unwrap()
        .frames(Port::Input)
        .reserve(Span::new(16384, 16384), Tag::new(19, 0))
        .unwrap();
    let output = codec
        .session(id)
        .unwrap()
        .frames(Port::Output)
        .reserve(Span::new(16384, 16384), Tag::default())
        .unwrap();
    let mut raw = s.alloc(16384, 4096);
    let mut pixels = vec![128; 12288];
    pixels[..8192].fill(91);
    raw.write_bytes(0, &pixels);
    s.with_device(|p, _| p.armed = true);
    let mark = s.records().len();
    let frame = codec
        .submit(
            &s,
            id,
            Request::Encode {
                input,
                output: Some(output),
                offset: 0,
                changes: None,
            },
        )
        .unwrap();
    let view = codec.producer_input(frame).unwrap();
    assert_eq!(view.offset(), 16384);
    assert_eq!(view.len(), 16384);
    let address = view.bus_addr().0;
    produce(&s, &mut raw, view);
    let result = s.run(codec.wait(&s, frame)).unwrap();
    assert_eq!(
        codec.producer_input(frame).err(),
        Some(mfc::Invalid::Job.into())
    );
    assert_eq!(result.output, Some(output));
    let traffic = Counters::<8>::of(&s.records()[mark..]);
    assert_eq!((traffic.dma_reads, traffic.dma_writes), (0, 0));
    s.with_device(|p, _| {
        assert_eq!(p.codec.failure(), None);
        let captured = p.codec.transfers().last().unwrap();
        assert_eq!(u64::from(captured.planes[0]), address);
        assert_eq!(u64::from(captured.planes[1]), address + 8192);
        assert_eq!(captured.input, [91; 16]);
        for (i, notification) in p.fabric.done().iter().enumerate() {
            assert_eq!(notification.route, route(i as u8));
            assert_eq!((notification.received, notification.tokens), (2, 1));
        }
    });
    s.run(router.stop(&s)).unwrap();
    s.run(codec.execute(&s, id, Request::Close)).unwrap();
    s.run(codec.stop(&s)).unwrap();
}
