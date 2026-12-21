//! One secure heap lends an NV12 surface to MFC, G2D and then DPP.
//! Integration windows and protection classes are synthetic. The
//! serialized engines share the simulator bus. There is no CPU staging.
use blit::{Engine as _, Rect, Storage};
use exynos_dpp::{Channel, Frame, Protection};
use exynos_dpp_model::{Engine, SERVICE, bind};
use exynos_g2d::{Config, Controller, Family, Format, Image, Job, Layer, Modifier, Pixel, regs};
use exynos_g2d_model::{MONITOR, Model, ModelConfig, Power};
use exynos_mfc as mfc;
use exynos_mfc_model::{Decode, MfcModel};
use gs_secure_buffer::{Config as Heap, Controller as Pool, Kind, Lease, Placement};
use gs_secure_buffer_model::Model as Trusty;
use hw::{BusAddr, DmaBuffer, Instant, Segment, Window};
use sim::{Ctx, Device, Sim, Width};
use smccc::Registers;
use smccc_model::{Conduit, Endpoint};
use video::{Arena, Codec, Memory, Port, Protected, Session, Span, Tag};

const BLIT: usize = 0x2_0000;
const DISPLAY: usize = 0x4_0000;
const IMAGE: u32 = 0x5000_0000;
type Buffer = Protected<Lease>;

#[derive(Clone, Copy)]
enum Client {
    Codec,
    Image,
    Scanout,
}

struct Pipeline {
    engine: MfcModel,
    g2d: Model,
    out: Engine,
    service: Client,
}
impl Device for Pipeline {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        match offset {
            DISPLAY.. => self.out.mmio_read(cx, offset - DISPLAY, width),
            BLIT.. => self.g2d.mmio_read(cx, offset - BLIT, width),
            _ => self.engine.mmio_read(cx, offset, width),
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        match offset {
            DISPLAY.. => self.out.mmio_write(cx, offset - DISPLAY, width, value),
            BLIT.. => self.g2d.mmio_write(cx, offset - BLIT, width, value),
            _ => self.engine.mmio_write(cx, offset, width, value),
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.engine
            .tick(cx)
            .into_iter()
            .chain(self.g2d.tick(cx))
            .chain(self.out.tick(cx))
            .min()
    }
    fn irq_asserted(&self) -> bool {
        self.engine.irq_asserted() || self.g2d.irq_asserted() || self.out.irq_asserted()
    }
}
impl Endpoint for Pipeline {
    fn input(&mut self, r: Registers) {
        self.service = match r {
            [0x8200_2010, 0, 37, ..] => {
                self.g2d.input(r);
                Client::Image
            }
            [0x8200_2010, 0, 3, ..] => {
                self.out.input(r);
                Client::Scanout
            }
            _ => {
                self.engine.input(r);
                Client::Codec
            }
        };
    }
    fn output(&self) -> Registers {
        match self.service {
            Client::Image => self.g2d.output(),
            Client::Scanout => self.out.output(),
            Client::Codec => self.engine.output(),
        }
    }
}
fn pipeline() -> Sim<Pipeline> {
    Sim::new(
        Pipeline {
            service: Client::Codec,
            engine: MfcModel::new(exynos_mfc_model::ModelConfig {
                security: Some(exynos_mfc_model::Security {
                    engine: 0,
                    firmware: IMAGE,
                    metadata: false,
                }),
                ..Default::default()
            }),
            g2d: Model::new(ModelConfig::default()),
            out: Engine::default(),
        },
        BusAddr(0x6000_0000),
    )
}

fn decode(
    s: &Sim<Pipeline>,
    setup: mfc::Setup,
    [code, system, context, workspace, input, output]: [Buffer; 6],
) -> [Buffer; 6] {
    use mfc::{
        Buffers, Controller as CodecEngine, Features, Instance, Request,
        security::{Core, Security},
    };
    let mut monitor = Conduit::new(s, Window::new(s.mmio(), exynos_mfc_model::MONITOR));
    let cfg = mfc::Config::new(Features::MEM_CLEAR | Features::WAIT_READY);
    let mut c = CodecEngine::<_, _, 1, 4>::new_protected(
        s.mmio(),
        Buffers::direct(code, system),
        cfg,
        Security {
            core: Core::First,
            firmware_iova: IMAGE,
        },
    )
    .unwrap();
    s.run(c.start_protected(s, &mut monitor)).unwrap();
    let address = output.iova();
    let storage = mfc::Storage::new(context, workspace, input, output);
    let id = c
        .register(Instance::new(storage, setup, 64).unwrap())
        .unwrap();
    s.run(c.execute(s, id, Request::Open)).unwrap();
    let span = Span::prefix(16384);
    let header = c
        .session(id)
        .unwrap()
        .frames(Port::Input)
        .reserve(span, Tag::default())
        .unwrap();
    s.run(c.execute(
        s,
        id,
        Request::Parse {
            input: header,
            data: Span::new(3, 10),
        },
    ))
    .unwrap();
    c.session(id)
        .unwrap()
        .frames(Port::Input)
        .release(header)
        .unwrap();
    s.run(c.execute(s, id, Request::Init(None))).unwrap();
    let src = c
        .session(id)
        .unwrap()
        .frames(Port::Input)
        .reserve(span, Tag::new(2, 40))
        .unwrap();
    let dst = c
        .session(id)
        .unwrap()
        .frames(Port::Output)
        .reserve(span, Tag::default())
        .unwrap();
    s.with_device(|p, _| {
        p.engine.decode(Decode {
            planes: [vec![235; 64 * 32], vec![128; 64 * 16], vec![]],
            ..Decode::default()
        });
    });
    let complete = s
        .run(c.execute(
            s,
            id,
            Request::Decode {
                input: src,
                data: Span::new(1, 12),
                output: dst,
            },
        ))
        .unwrap();
    assert_eq!(complete.output, Some(dst));
    s.with_device(|p, _| {
        let transfer = p.engine.transfers().last().unwrap();
        assert_eq!(u64::from(transfer.planes[0]), address.0);
        assert_eq!(u64::from(transfer.planes[1]), address.0 + 2048);
    });
    for (port, ticket) in [(Port::Input, src), (Port::Output, dst)] {
        c.session(id).unwrap().frames(port).release(ticket).unwrap();
    }
    s.run(c.execute(s, id, Request::Close)).unwrap();
    s.run(c.stop_protected(s, &mut monitor)).unwrap();
    let released = c.into_protected_buffers().ok().unwrap();
    let [Some(instance)] = released.instances else {
        panic!()
    };
    let storage = instance.into_storage();
    [
        storage.output,
        storage.input,
        storage.workspace,
        storage.context,
        released.buffers.system,
        released.buffers.firmware,
    ]
}

fn compose(s: &Sim<Pipeline>, input: Buffer, output: Buffer) -> [Buffer; 2] {
    let source = input.iova();
    let target = output.iova();
    let cmd = s.alloc(regs::BYTES, 64);
    s.with_device(|p, _| p.g2d.lists(&cmd)).unwrap();
    let monitor = Conduit::new(s, Window::new(s.mmio(), BLIT + MONITOR));
    let mut c = Controller::<_, _, 2, 1, _, _>::protected(
        Window::new(s.mmio(), BLIT),
        Config::new(Family::Zuma),
        [input, output],
        cmd,
        monitor,
    )
    .unwrap();
    let mut power = Power::default();
    s.run(c.start(s, &mut power)).unwrap();
    assert!(c.buffers().is_protected(0).unwrap());
    let layers = [
        Layer::image(
            Image::new(
                Format::new(Pixel::Nv12, Modifier::Mfc),
                64,
                32,
                Storage::one(0),
            ),
            Rect::from_size(64, 32),
        ),
        Layer::solid(0xff35_229b, Rect::new(4, 4, 8, 8)),
    ];
    let dst = Image::new(Format::linear(Pixel::Abgr8888), 64, 32, Storage::one(1));
    s.run(c.run(s, &mut power, &Job::new(dst, &layers, 60)))
        .unwrap();
    s.run(c.stop(s, &mut power)).unwrap();
    s.with_device(|p, _| {
        assert_eq!(p.g2d.errors().len(), 0);
        let frame = p.g2d.frames().last().unwrap();
        assert_eq!(frame.protection, 0x100_0002);
        assert_eq!(frame.sources[0].unwrap().planes.segments[0].addr, source);
        assert_eq!(frame.target.planes.segments[0].addr, target);
        assert!(frame.rendered);
    });
    c.into_parts().0
}

fn display(s: &Sim<Pipeline>, output: &Buffer) {
    let mut monitor = Conduit::new(s, Window::new(s.mmio(), DISPLAY + SERVICE));
    let mut protection = Protection::new(0).unwrap();
    let mut route = false;
    let mut dpp = bind(
        Window::new(s.mmio(), DISPLAY),
        exynos_dpp::Config::new(Channel::Graphics(0)),
    )
    .unwrap();
    s.run(dpp.configure(s)).unwrap();
    protection
        .set(&mut dpp, &mut monitor, true, |active| route = active)
        .unwrap();
    assert!(route);
    let data = Arena::of(output).unwrap().segment();
    let image = Format::linear(Pixel::Abgr8888)
        .scanout(Family::Zuma, 64, 32, data)
        .unwrap();
    let layer = scanout::Layer::full(image);
    dpp.submit(s, &Frame::linear(&layer)).unwrap();
    s.with_device(|p, cx| {
        p.out.trigger();
        assert_eq!(p.out.sample(cx, 5, 5), Some(0xff35_229b));
        assert_eq!(p.out.sample(cx, 40, 17), Some(0xffff_ffff));
        p.out.complete();
    });
    s.run(dpp.finish(s)).unwrap();
    protection
        .set(&mut dpp, &mut monitor, false, |active| route = active)
        .unwrap();
    assert!(!route);
    s.run(dpp.stop(s)).unwrap();
}

#[test]
fn lend_decode_compose_scanout_and_reclaim() {
    let s = pipeline();
    let mut format = mfc::Format::new(mfc::Pixel::Nv12, 64);
    format.packing = mfc::Packing::Single;
    let setup = mfc::Setup::decoder(Codec::Vp8, format);
    let bytes = [
        mfc::wire::FIRMWARE_BYTES,
        mfc::wire::SYSTEM_BYTES,
        mfc::wire::context_bytes(setup.mode()).unwrap(),
        1 << 20,
        65_536,
        65_536,
        65_536,
    ];
    let heap = Heap {
        protection_id: 5,
        alignment: 65536,
        kind: Kind::Contiguous,
        video_padding: false,
        dynamic: false,
    };
    let mut pages = bytes.map(|n| [s.alloc(heap.layout(n).unwrap().bytes as usize, 65536)]);
    let mut scratch = [[Segment::default(); 1]; 7];
    let mut pool = Pool::<_, 7>::new();
    let mut service = Trusty::default();
    let mut regions = Vec::new();
    for (i, ((page, segments), size)) in pages.iter_mut().zip(&mut scratch).zip(bytes).enumerate() {
        let physical = page[0].bus_addr();
        // The two shared image mappings use identity IOVAs. The firmware
        // and private codec mappings use separate IOVA and physical space.
        let iova = if i < 5 {
            BusAddr(u64::from(IMAGE) + i as u64 * 0x40_0000)
        } else {
            s.with_device(|p, _| p.g2d.map_protected(&page[0])).unwrap();
            physical
        };
        let key = pool
            .reserve(&s, heap, size, Placement::At(iova), page, segments)
            .unwrap();
        let window = pool.lend(&s, &mut service, &key).unwrap();
        assert_eq!(service.translate(heap.protection_id, iova), Some(physical));
        let area = Arena::new(window).unwrap();
        if i < 6 {
            s.with_device(|p, _| p.engine.map_iova(area, Segment::new(physical, window.len)));
        }
        regions.push(Protected::new(key, area));
    }
    let target = regions.pop().unwrap();
    let [source, input, workspace, context, system, code] =
        decode(&s, setup, regions.try_into().unwrap());
    let [source, target] = compose(&s, source, target);
    display(&s, &target);
    s.with_device(|p, _| {
        assert!(!p.engine.monitor().engine() && !p.engine.monitor().firmware());
        assert!(!p.g2d.monitor().engine());
        assert_eq!(p.out.calls.len(), 2);
    });
    assert_eq!(service.grants().len(), 7);
    for owner in [target, source, input, workspace, context, system, code] {
        let lease = owner.into_inner();
        pool.reclaim(&s, &mut service, &lease).unwrap();
        let backing = pool.release(&s, &lease).unwrap();
        assert_eq!(backing.pages[0].read_u32_le(0), 0);
    }
    assert_eq!(pool.occupied(), 0);
    assert_eq!(service.grants().len(), 0);
}
