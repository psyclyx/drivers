//! Firmware-mediated session lifecycles with independent scheduled returns.
mod common;
use exynos_mfc::{
    Allocation, Buffers, Cache, Changes, Coding, Command, Completion, Config, Controller, Decoder,
    Encoder, Error, Fault as DeviceFault, Features, Feed, Format, Id, Instance, Invalid, Kind,
    Phase, Pixel, QueueBuffers, Reason, Request, Roi, Route, Setup, State, Storage, Tuning,
    Unsupported, Wait,
    encoder::{Avc, Control, Gop, Hevc, Layers, Qp, Slices, Target, Vp},
    nal, regs as r, wire,
};
use exynos_mfc_model::{
    Decode, Emit, Encode, Fault, Header, MfcModel, ModelConfig, SIDE, Show, sequence,
};
use hw::{
    DmaBuffer, Mmio, Reg, Window,
    time::{ms, us},
};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use video::{Codec, Ownership, Port, Rate, Session, Size, Span, Tag, Ticket};

type World = Sim<MfcModel>;
type Map = SimDma<MfcModel>;
type Driver = Controller<'static, SimMmio<MfcModel>, Map, 2, 8>;

fn config() -> Config<'static> {
    let mut c = Config::new(Features(0x7fff_ffff));
    c.frequency = 600_000;
    c.timeouts = common::fast();
    c
}
fn dma(s: &World, bytes: usize) -> Map {
    let d = s.alloc(bytes, 4096);
    s.with_device(|m, _| m.map(&d));
    d
}
fn memory(s: &World) -> Buffers<Map> {
    Buffers {
        firmware: dma(s, wire::FIRMWARE_BYTES as usize),
        system: dma(s, wire::SYSTEM_BYTES as usize),
        queue: Some(QueueBuffers {
            input: dma(s, nal::BUFFER),
            output: dma(s, nal::BUFFER),
        }),
    }
}
fn world(config: Config<'static>, model: ModelConfig) -> (World, Driver) {
    let s = Sim::new(MfcModel::new(model), DMA_BASE);
    let c = Controller::new(s.mmio(), memory(&s), config).unwrap();
    (s, c)
}
fn image() -> Vec<u8> {
    vec![0x71; wire::FIRMWARE_BYTES as usize]
}
fn active() -> (World, Driver) {
    let (s, mut c) = world(config(), ModelConfig::default());
    s.run(c.start(&s, &image())).unwrap();
    (s, c)
}
fn setup(s: &World, setup: Setup, bytes: usize) -> Instance<Map, 8> {
    let mut d = Storage::new(
        dma(s, wire::context_bytes(setup.mode()).unwrap() as usize),
        dma(s, bytes),
        dma(s, 8 * 16_384),
        dma(s, 8 * 16_384),
    );
    if matches!(setup,Setup::Decode{controls,..} if controls.raw_hdr) {
        d.metadata = Some(dma(s, 65_536));
    }
    Instance::new(d, setup, 64).unwrap()
}
fn cmd(s: &World, c: &mut Driver, id: Id, request: Request<'_>) -> Completion {
    let result = s.run(c.execute(s, id, request));
    s.with_device(|m, _| assert_eq!(m.failure(), None, "commands {:?}", m.commands()));
    let result = result.unwrap();
    assert_eq!(result.status.error(), 0);
    result
}
fn reserve(c: &mut Driver, id: Id, port: Port, index: u32, tag: u32) -> Ticket {
    c.session(id)
        .unwrap()
        .frames(port)
        .reserve(
            Span::new(16_384 * index, 16_384),
            Tag::new(tag, u64::from(tag) * 2000),
        )
        .unwrap()
}
fn source(s: &World, c: &mut Driver, id: Id, index: u32, tag: u32) -> Ticket {
    let t = reserve(c, id, Port::Input, index, tag);
    c.session(id)
        .unwrap()
        .frames(Port::Input)
        .write(s, t, 0, &[tag as u8; 16])
        .unwrap();
    t
}
fn pair(s: &World, c: &mut Driver, id: Id, index: u32, tag: u32) -> (Ticket, Ticket) {
    (
        source(s, c, id, index, tag),
        reserve(c, id, Port::Output, index, 0),
    )
}
fn release(c: &mut Driver, id: Id, done: Completion) {
    for (p, t) in [(Port::Input, done.input), (Port::Output, done.output)] {
        if let Some(t) = t {
            c.session(id).unwrap().frames(p).release(t).unwrap();
        }
    }
}
fn read<const N: usize>(s: &World, c: &mut Driver, id: Id, t: Ticket, offset: u32) -> [u8; N] {
    let mut v = [0; N];
    c.session(id)
        .unwrap()
        .frames(Port::Output)
        .read(s, t, offset, &mut v)
        .unwrap();
    v
}
fn open(s: &World, c: &mut Driver, context: Instance<Map, 8>) -> Id {
    let id = c.register(context).unwrap();
    assert_eq!(cmd(s, c, id, Request::Open).reason, Reason::Open);
    id
}
fn parse(s: &World, c: &mut Driver, id: Id) -> Completion {
    let input = source(s, c, id, 0, 2);
    cmd(
        s,
        c,
        id,
        Request::Parse {
            input,
            data: Span::new(3, 10),
        },
    )
}
fn decode(input: Ticket, output: Ticket) -> Request<'static> {
    Request::Decode {
        input,
        data: Span::new(1, 12),
        output,
    }
}
fn encode(input: Ticket, output: Ticket) -> Request<'static> {
    Request::Encode {
        input,
        output: Some(output),
        offset: 19,
        changes: None,
    }
}
fn format(pixel: Pixel) -> Format {
    Format::new(pixel, 64)
}
fn decoder(s: &World, c: &mut Driver, codec: Codec) -> Id {
    let id = open(
        s,
        c,
        setup(s, Setup::decoder(codec, format(Pixel::Nv12)), 1 << 20),
    );
    let done = parse(s, c, id);
    release(c, id, done);
    cmd(s, c, id, Request::Init(None));
    id
}
fn settings(codec: Coding, pixel: Pixel) -> Encoder {
    Encoder::new(
        codec,
        Size::new(64, 32).unwrap(),
        format(pixel),
        Rate::new(30, 1).unwrap(),
    )
}
fn h264() -> Encoder {
    settings(
        Coding::Avc(Avc {
            cabac: true,
            level: 41,
            profile: 2,
            ..Avc::default()
        }),
        Pixel::Nv12,
    )
}
fn encoder(s: &World, c: &mut Driver, settings: Encoder) -> Id {
    let id = open(s, c, setup(s, Setup::Encode(settings), 131_072));
    let output = reserve(c, id, Port::Output, 0, 0);
    let header = cmd(
        s,
        c,
        id,
        Request::Header {
            output: Some(output),
            offset: 16,
        },
    );
    release(c, id, header);
    cmd(s, c, id, Request::Init(None));
    id
}
fn reg(s: &World, r: Reg<u32>) -> u32 {
    s.with_device(|m, _| m.word(r))
}
fn fault(s: &World, f: Fault) {
    s.with_device(|m, _| m.inject(f));
}
fn script(s: &World, d: Decode) {
    s.with_device(|m, _| m.decode(d));
}
fn bitstream(s: &World, e: Encode) {
    s.with_device(|m, _| m.encode(e));
}
fn close(s: &World, c: &mut Driver, id: Id) {
    cmd(s, c, id, Request::Close);
    c.detach(id).unwrap();
}

#[path = "session/decode.rs"]
mod decode;
#[path = "session/encode.rs"]
mod encode;
#[path = "session/formats.rs"]
mod formats;

#[path = "session/queue.rs"]
mod queue;

#[path = "session/control.rs"]
mod control;

#[path = "session/cache.rs"]
mod cache;

#[path = "session/qos.rs"]
mod qos;
