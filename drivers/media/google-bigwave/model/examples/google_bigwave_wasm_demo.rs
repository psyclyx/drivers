//! Two scripted AV1 register jobs, readback, interrupt drain and abort.
use google_bigwave::{
    Access, Binding, Buffer, Config, Field, Id, Job, Profile, Revision, Status, Stream, Token,
};
use google_bigwave::{Bandwidth, Controller, Opp, Policy, Result, Traffic, Vote, Votes};
use google_bigwave_model::{Frame, Model, ModelConfig, Read, Write};
use hw::Mmio;
use sim::Sim;
use sim::{DMA_BASE, SimDma};
use video::{Direction, Rate, Size, Span, Tag};

const WORDS: usize = 32;

fn fields() -> [Field; WORDS] {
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
fn cfg() -> Config {
    Config::new(Revision::Wave, WORDS as u16)
}
fn world() -> Sim<Model> {
    Sim::new(Model::new(ModelConfig::default()), DMA_BASE)
}
fn stream() -> Stream {
    Stream::new(Size::new(640, 384).unwrap(), Rate::new(30, 1).unwrap())
}
fn alloc(s: &Sim<Model>) -> SimDma<Model> {
    let d = s.alloc(8192, 4096);
    s.with_device(|m, _| m.map(&d));
    d
}
#[derive(Clone, Copy, Debug)]
struct Ports {
    session: Id,
    source: Buffer,
    target: Buffer,
}
fn bindings(p: Ports) -> [Binding; 2] {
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
fn image(direction: Direction) -> [u32; WORDS] {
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
fn push<M: Mmio, D: video::Memory, const S: usize, const N: usize>(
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
fn script() -> Frame {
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
async fn path<M: Mmio>(s: &Sim<Model>, m: M) -> Result<()> {
    let rules = fields();
    let mut storage = [0u32; WORDS];
    let mut c = Controller::<_, _, 2, 4>::new(m, cfg())?;
    let profile = Profile::new(&rules)?;
    let id = c.open(profile, &mut storage, stream())?;
    let source = c.map(id, alloc(s), Access::Read)?;
    let target = c.map(id, alloc(s), Access::Write)?;
    let ports = Ports {
        session: id,
        source,
        target,
    };
    let identity = c.start(s).await?;
    assert!(
        identity
            .capabilities
            .contains(google_bigwave::Capabilities::AV1)
    );
    let mut votes = Votes::default();
    let mut provider = google_bigwave_model::Power::default();
    let opp = [Opp {
        units: 32000,
        khz: 400_000,
    }];
    let bw = [Traffic::common(
        32000,
        Bandwidth {
            read: 200,
            write: 100,
            peak: 250,
        },
    )];
    let policy = Policy::new(c.config().revision, &opp, &bw, 0)?;
    for direction in [Direction::Decode, Direction::Encode] {
        c.write(source, 20, b"hello")?;
        let token = push(&mut c, ports, direction)?;
        assert_eq!(c.next_job()?.unwrap().token(), token);
        let plan = c
            .reserve(s, policy, &mut votes, &mut provider)
            .await?
            .unwrap();
        s.with_device(|m, _| m.enqueue(script()));
        let done = c.execute(s, plan).await?;
        assert!(done.successful());
        assert_eq!(done.token, token);
        let (result, data) = c.session(id)?.result().unwrap();
        assert_eq!(result, done);
        assert_eq!(data[2], done.status.0);
        assert_eq!(data[12], 0x1234_5678);
        assert_eq!(data[13], u32::MAX);
        assert_eq!(
            done.last_read,
            c.session(id)?.mapping(source)?.0.base() + 20
        );
        assert_eq!(
            done.last_write,
            c.session(id)?.mapping(target)?.0.base() + 129
        );
        assert_eq!(done.work.direction, direction);
        let mut output = [0; 5];
        c.read(s, target, 129, &mut output)?;
        assert_eq!(output, [5, 4, 3, 2, 1]);
        s.with_device(|m, _| {
            let job = m.requests().last().unwrap();
            assert_eq!(job.reads, [b"hello"]);
            assert_eq!(job.direction, direction);
            assert!(job.high_depth);
            assert_eq!(m.failure(), None);
        });
        c.release(token)?;
    }
    let token = push(&mut c, ports, Direction::Decode)?;
    let plan = c
        .reserve(s, policy, &mut votes, &mut provider)
        .await?
        .unwrap();
    c.launch(s, plan)?;
    let aborted = c.abort(s, token).await?;
    assert!(!aborted.successful());
    c.release(token)?;
    let src = c.unmap(source)?;
    let dst = c.unmap(target)?;
    s.with_device(|m, _| {
        m.unmap(&src);
        m.unmap(&dst);
    });
    c.close(id)?;
    c.stop(s).await?;
    println!(
        "AV1 reservation {} kHz, {} peak bytes/s",
        votes.active().khz,
        votes.active().bandwidth.traffic().peak
    );
    votes.apply(&mut provider, s, Vote::default()).await
}
fn main() {
    protected();
    let s = world();
    s.run(path(&s, s.mmio())).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.failure(), None);
        println!(
            "Bigwave processed decode and encode, {} launches including abort",
            m.requests().len()
        );
    });
}

fn protected() {
    use google_bigwave_model::MONITOR;
    use video::{Arena, Protected};

    let model = ModelConfig {
        protected: true,
        padding: Some(7),
        ..ModelConfig::default()
    };
    let s = Sim::new(Model::new(model), DMA_BASE);
    let region = || {
        let d = alloc(&s);
        let window = Arena::of(&d).unwrap();
        Protected::new(d, window)
    };
    let rules = fields();
    let mut bank = [0; WORDS];
    let mut c = Controller::<_, _, 1, 2>::new(s.mmio(), cfg()).unwrap();
    let session = c
        .open(Profile::new(&rules).unwrap(), &mut bank, stream())
        .unwrap();
    let source = c.map(session, region(), Access::Read).unwrap();
    let target = c.map(session, region(), Access::Write).unwrap();
    let mut monitor = smccc_model::Conduit::new(&s, hw::Window::new(s.mmio(), MONITOR));
    s.run(c.start(&s)).unwrap();
    assert_eq!(
        c.padding(&s, &mut monitor, source, Span::new(16, 1024)),
        Ok(7)
    );
    let token = push(
        &mut c,
        Ports {
            session,
            source,
            target,
        },
        Direction::Decode,
    )
    .unwrap();
    let plan = c.next_job().unwrap().unwrap();
    s.with_device(|m, _| m.enqueue(script()));
    let done = s.run(c.execute_protected(&s, &mut monitor, plan)).unwrap();
    assert!(done.successful());
    c.release(token).unwrap();
    s.run(c.stop_protected(&s, &mut monitor)).unwrap();
    assert!(c.into_protected_sessions().is_ok());
    println!("Protected AV1 frame completed with monitor acknowledgement");
}
