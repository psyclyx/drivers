//! Shared synthetic compiler profile and hardware transaction.
use google_bigwave::{
    Access, Binding, Buffer, Config, Controller, Field, Id, Job, Result, Revision, Status, Stream,
    Token,
};
use google_bigwave_model::{Frame, Model, ModelConfig, Read, Write};
use hw::Mmio;
use sim::{DMA_BASE, Sim, SimDma};
use video::{Direction, Rate, Size, Span, Tag};

pub(crate) const WORDS: usize = 32;

pub(crate) fn fields() -> [Field; WORDS] {
    let mut fields = [Field::Skip; WORDS];
    fields[2] = Field::Value(Status::MODE.0 | Status::CODING_MODE);
    fields[3] = Field::Value(u32::MAX);
    fields[4] = Field::Value(0xffff);
    fields[9] = Field::address(Access::Read, 16);
    fields[10] = Field::address(Access::Write, 64);
    fields[11] = Field::Pointer {
        access: Access::Both,
        alignment: 256,
        optional: true,
    };
    fields[12] = Field::Value(u32::MAX);
    fields
}
pub(crate) fn cfg() -> Config {
    Config::new(Revision::Wave, WORDS as u16)
}
pub(crate) fn world() -> Sim<Model> {
    Sim::new(Model::new(ModelConfig::default()), DMA_BASE)
}
pub(crate) fn stream() -> Stream {
    Stream::new(Size::new(640, 384).unwrap(), Rate::new(30, 1).unwrap())
}
pub(crate) fn alloc(s: &Sim<Model>) -> SimDma<Model> {
    let d = s.alloc(8192, 4096);
    s.with_device(|m, _| m.map(&d));
    d
}
#[derive(Clone, Copy, Debug)]
pub(crate) struct Ports {
    pub(crate) session: Id,
    pub(crate) source: Buffer,
    pub(crate) target: Buffer,
}
pub(crate) fn bindings(p: Ports) -> [Binding; 2] {
    [
        Binding {
            word: 9,
            buffer: p.source,
            span: Span::new(16, 1024),
        },
        Binding {
            word: 10,
            buffer: p.target,
            span: Span::new(128, 4096),
        },
    ]
}
pub(crate) fn image(direction: Direction) -> [u32; WORDS] {
    let mut image = [0u32; WORDS];
    image[2] = if direction == Direction::Decode {
        2 | 1 << 21
    } else {
        2 << 21
    };
    image[3] = 0x20_0001;
    image[4] = 0x100;
    image[12] = 0xabcd_0123;
    image
}
pub(crate) fn push<M: Mmio, D: video::Memory, const S: usize, const N: usize>(
    c: &mut Controller<'_, M, D, S, N>,
    p: Ports,
    dir: Direction,
) -> Result<Token> {
    c.enqueue(
        p.session,
        Job {
            image: &image(dir),
            bindings: &bindings(p),
            tag: Tag::new(0x71, 8000),
        },
    )
}
pub(crate) fn script() -> Frame {
    Frame {
        reads: vec![Read {
            word: 9,
            offset: 4,
            bytes: 5,
        }],
        writes: vec![Write {
            word: 10,
            offset: 1,
            data: vec![5, 4, 3, 2, 1],
        }],
        updates: vec![(12, 0x1234_5678), (13, u32::MAX)],
        ..Frame::default()
    }
}
