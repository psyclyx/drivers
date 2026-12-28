//! One simulated core with small sessions.
#![allow(dead_code)]
use hw::{Bound, Mmio, time::us};
use qcom_iris::{
    Buffers, Codec, Config, Controller, Decoder, Encoder, Event, Id, Instance, Operation, Pixel,
    Port, Rate, Result, SHARED, Sequence, Session, Setup, Size, Slice, SliceKind, Span, Storage,
    Tag, Ticket, Timeouts, Window, WindowKind,
};
use qcom_iris_model::{Model, ModelConfig, Port as Provider, Power};
use sim::{DMA_BASE, Sim, SimDma};

pub(crate) const SLOTS: usize = 16;
pub(crate) type Core<'a, M> = Controller<'a, M, SimDma<Model>, 2, SLOTS>;

pub(crate) fn fast() -> Timeouts {
    Timeouts {
        boot: Bound::new(us(500), us(50)),
        response: Bound::new(us(1000), us(50)),
        collapse: Bound::new(us(500), us(50)),
        idle: Bound::new(us(100), us(20)),
        noc: Bound::new(us(100), us(20)),
        retry: us(1),
        attempts: 5,
        reset: us(10),
    }
}
pub(crate) fn cfg() -> Config<'static> {
    Config {
        timeouts: fast(),
        windows: &[
            Window {
                kind: WindowKind::Timer,
                address: 0xffa0_0000,
                bytes: 4096,
            },
            Window {
                kind: WindowKind::AlwaysOn,
                address: 0xff80_f000,
                bytes: 4096,
            },
        ],
        slices: &[Slice {
            kind: SliceKind::Decode,
            id: 5,
            bytes: 1 << 20,
        }],
        log: 3,
        ..Config::canoe_v2(8_000_000_000)
    }
}
pub(crate) fn world() -> Sim<Model> {
    world_with(ModelConfig::default())
}
pub(crate) fn world_with(config: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(config), DMA_BASE)
}
pub(crate) fn alloc(s: &Sim<Model>, n: usize) -> SimDma<Model> {
    let d = s.alloc(n, 4096);
    s.with_device(|m, _| m.map(&d));
    d
}
pub(crate) const fn size(width: u16, height: u16) -> Size {
    Size { width, height }
}
pub(crate) fn decoder(codec: Codec) -> Decoder {
    Decoder {
        pictures: 6,
        ..Decoder::new(codec, size(320, 240))
    }
}
pub(crate) fn encoder(codec: Codec) -> Encoder {
    Encoder::new(
        codec,
        size(320, 240),
        Pixel::Nv12,
        Rate::new(30, 1).unwrap(),
        2_000_000,
    )
}
/// Header of a progressive eight-bit stream.
pub(crate) fn header(width: u16, height: u16) -> Sequence {
    let mut s = Sequence {
        width: width.next_multiple_of(16),
        height: height.next_multiple_of(16),
        luma: 8,
        chroma: 8,
        coded_frames: 1,
        outputs: 4,
        profile: 4,
        level: 3,
        ..Sequence::default()
    };
    s.crop.right = s.width - width;
    s.crop.bottom = s.height - height;
    s
}
/// Input and output slots of a session in bytes.
pub(crate) fn slots(setup: &Setup) -> [u32; 2] {
    let plan = setup.plan(2).unwrap();
    [plan.input, plan.output].map(|n| n.next_multiple_of(4096))
}
pub(crate) fn instance(s: &Sim<Model>, setup: Setup) -> Instance<SimDma<Model>, SLOTS> {
    let plan = setup.plan(2).unwrap();
    let [input, output] = slots(&setup);
    let storage = Storage {
        work: alloc(s, plan.bytes() as usize),
        input: alloc(s, input as usize * 4),
        output: alloc(s, output as usize * 6),
    };
    Instance::new(storage, setup, 2).unwrap()
}
pub(crate) fn open<'a, M: Mmio>(
    s: &Sim<Model>,
    m: M,
    scratch: &'a mut [u32],
    cfg: &Config<'a>,
) -> Core<'a, M> {
    let shared = alloc(s, SHARED);
    Controller::new(m, Buffers { shared, scratch }, *cfg).unwrap()
}
pub(crate) async fn bring_up<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    power: &mut Power,
) -> Result<()> {
    c.start(s, &mut Provider { sim: s, power }).await
}
/// Execute an operation. Only returned buffers may accompany it.
pub(crate) async fn run<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    id: Id,
    op: Operation,
) -> Result<()> {
    let result = c
        .execute(s, id, op, |_, e| match (op, e) {
            (Operation::Stop(_), Event::Input(d) | Event::Output(d)) if d.payload.len == 0 => {}
            _ => panic!("{e:?} during {op:?}"),
        })
        .await;
    if result.is_err() {
        clean(s);
    }
    result
}
pub(crate) fn fill<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    id: Id,
    slot: u32,
    data: &[u8],
    time: u64,
) -> Ticket {
    let bytes = slots(c.instance(id).unwrap().setup())[0];
    let mut view = c.session(id).unwrap();
    let mut frames = view.frames(Port::Input);
    let ticket = frames
        .reserve(Span::new(slot * bytes, bytes), Tag::new(slot, time))
        .unwrap();
    frames.write(s, ticket, 0, data).unwrap();
    ticket
}
/// Queue one input with this payload.
pub(crate) fn feed<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    id: Id,
    slot: u32,
    data: &[u8],
    time: u64,
) -> Result<Ticket> {
    let ticket = fill(s, c, id, slot, data, time);
    let bytes = match c.instance(id)?.setup() {
        Setup::Decode(_) => data.len() as u32,
        Setup::Encode(_) => c.instance(id)?.plan().input,
    };
    c.queue_input(s, id, ticket, Span::prefix(bytes), false)?;
    Ok(ticket)
}
/// Queue one empty output.
pub(crate) fn offer<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    id: Id,
    slot: u32,
) -> Result<Ticket> {
    let bytes = slots(c.instance(id)?.setup())[1];
    let ticket = c
        .session(id)?
        .frames(Port::Output)
        .reserve(Span::new(slot * bytes, bytes), Tag::new(0x100 + slot, 0))
        .unwrap();
    c.queue_output(s, id, ticket)?;
    Ok(ticket)
}
pub(crate) async fn next<M: Mmio>(s: &Sim<Model>, c: &mut Core<'_, M>, id: Id) -> Result<Event> {
    let (from, event) = c.wait_next(s).await?;
    assert_eq!(from, id);
    Ok(event)
}
pub(crate) fn read<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    id: Id,
    ticket: Ticket,
    len: usize,
) -> Vec<u8> {
    let mut data = vec![0; len];
    c.session(id)
        .unwrap()
        .frames(Port::Output)
        .read(s, ticket, 0, &mut data)
        .unwrap();
    data
}
pub(crate) fn release<M: Mmio>(c: &mut Core<'_, M>, id: Id, port: Port, ticket: Ticket) {
    c.session(id).unwrap().frames(port).release(ticket).unwrap();
}
/// Nothing went wrong on the other side.
pub(crate) fn clean(s: &Sim<Model>) {
    assert_eq!(s.with_device(|m, _| m.violation()), None);
}
/// What an error waited for.
pub(crate) const fn waited(e: &qcom_iris::Error) -> Option<qcom_iris::Wait> {
    match e {
        qcom_iris::Error::Timeout { waiting_for, .. } => Some(*waiting_for),
        _ => None,
    }
}
