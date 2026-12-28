//! One simulated core with small sessions.
#![allow(dead_code)]
use hw::{Bound, Mmio, time::us};
use qcom_eva::{
    Access, Buffer, Buffers, Config, Controller, Error, Event, Feature, Id, Instance, Job, Kind,
    Operation, Request, Result, SHARED, Setup, Slice, SliceUser, Span, Storage, Timeouts, Wait,
};
use qcom_eva_model::{Model, ModelConfig, PREFIX, Port as Provider, Power, payload};
use sim::{DMA_BASE, Sim, SimDma};

pub(crate) const LEASES: usize = 8;
pub(crate) type Core<'a, M> = Controller<'a, M, SimDma<Model>, 2, LEASES>;
/// Client data of one session.
pub(crate) const DATA: usize = 64 * 1024;
pub(crate) const FENCES: u32 = 0xfe50_0000;

pub(crate) fn fast() -> Timeouts {
    Timeouts {
        boot: Bound::new(us(500), us(50)),
        response: Bound::new(us(3000), us(50)),
        collapse: Bound::new(us(500), us(50)),
        handoff: Bound::new(us(100), us(20)),
        idle: Bound::new(us(100), us(20)),
        noc: Bound::new(us(100), us(20)),
        bridge: Bound::new(us(100), us(20)),
        withdraw: us(1),
        retry: us(1),
        attempts: 5,
        settle: us(1),
        pulse: us(1),
    }
}
pub(crate) fn cfg() -> Config<'static> {
    Config {
        timeouts: fast(),
        fences: FENCES,
        slices: &[
            Slice {
                user: SliceUser::Fdu,
                id: 28,
            },
            Slice {
                user: SliceUser::Mpu,
                id: 28,
            },
            Slice {
                user: SliceUser::Processor,
                id: 29,
            },
        ],
        ..Config::canoe_v2(4_000_000_000, 0x2_0850)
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
pub(crate) fn shared(s: &Sim<Model>) -> SimDma<Model> {
    let d = s.alloc(SHARED, 1 << 20);
    s.with_device(|m, _| m.map(&d));
    d
}
pub(crate) fn instance(s: &Sim<Model>) -> Instance<SimDma<Model>, LEASES> {
    let setup = Setup::default();
    let storage = Storage {
        scratch: alloc(s, setup.scratch_bytes().unwrap() as usize),
        data: alloc(s, DATA),
    };
    Instance::new(storage, setup).unwrap()
}
pub(crate) fn open<'a, M: Mmio>(
    s: &Sim<Model>,
    m: M,
    scratch: &'a mut [u32],
    cfg: &Config<'a>,
) -> Core<'a, M> {
    let shared = shared(s);
    Controller::new(m, Buffers { shared, scratch }, *cfg).unwrap()
}
pub(crate) async fn bring_up<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    power: &mut Power,
) -> Result<()> {
    c.start(s, &mut Provider { sim: s, power }).await
}
/// Execute an operation without other events.
pub(crate) async fn run<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    id: Id,
    op: Operation,
) -> Result<()> {
    c.execute(s, id, op, |_, e| {
        assert!(matches!(e, Event::Failed(_)), "{e:?} during {op:?}");
    })
    .await
}
pub(crate) async fn session<M: Mmio>(s: &Sim<Model>, c: &mut Core<'_, M>) -> Result<Id> {
    let id = c.register(&mut Some(instance(s)))?;
    run(s, c, id, Operation::Open).await?;
    Ok(id)
}
#[allow(clippy::unnecessary_wraps, reason = "packets take optional buffers")]
pub(crate) const fn buffer(offset: u32, len: u32, access: Access) -> Option<Buffer> {
    Some(Buffer {
        span: Span::new(offset, len),
        access,
    })
}
/// Submit a packet of the model with these buffers.
pub(crate) fn submit<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    id: Id,
    kind: Kind,
    buffers: &[Option<Buffer>],
) -> Result<Job> {
    let outputs: Vec<bool> = buffers
        .iter()
        .map(|b| b.is_some_and(|b| b.access == Access::Write))
        .collect();
    let request = Request {
        kind,
        stream: 3,
        transaction: 0x1_0000_0002,
        payload: &payload(&outputs),
        buffers,
        at: PREFIX,
    };
    c.submit(s, id, request)
}
/// A frame that copies one range to another.
pub(crate) fn frame<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    id: Id,
    from: u32,
    to: u32,
) -> Result<Job> {
    let buffers = [
        buffer(from, 256, Access::Read),
        buffer(to, 256, Access::Write),
    ];
    submit(s, c, id, Kind::Frame(Feature::Dmm), &buffers)
}
pub(crate) async fn next<M: Mmio>(s: &Sim<Model>, c: &mut Core<'_, M>, id: Id) -> Result<Event> {
    let (from, event) = c.wait_next(s).await?;
    assert_eq!(from, id);
    Ok(event)
}
/// The reply to this submission, without an error.
pub(crate) async fn answered<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    id: Id,
    job: Job,
) -> Result<()> {
    match next(s, c, id).await? {
        Event::Reply(r) => assert_eq!((r.job, r.error), (job, 0)),
        e => panic!("{e:?}"),
    }
    Ok(())
}
pub(crate) fn read<M: Mmio>(
    s: &Sim<Model>,
    c: &Core<'_, M>,
    id: Id,
    at: u32,
    len: usize,
) -> Vec<u8> {
    let mut data = vec![0; len];
    c.instance(id).unwrap().read(s, at, &mut data).unwrap();
    data
}
/// Nothing went wrong on the other side.
pub(crate) fn clean(s: &Sim<Model>) {
    assert_eq!(s.with_device(|m, _| m.violation()), None);
}
/// What an error waited for.
pub(crate) const fn waited(e: &Error) -> Option<Wait> {
    match e {
        Error::Timeout { waiting_for, .. } => Some(*waiting_for),
        _ => None,
    }
}
