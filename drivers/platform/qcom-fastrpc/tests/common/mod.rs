//! Fixed synthetic identities and DMA pool.
#![allow(dead_code)]
use hw::{
    Bound,
    time::{ms, us},
};
use qcom_fastrpc::{
    Access, Attributes, Buffers, Config, Controller, Domain, Identity, Input, Method, Operation,
    Output, Protocol, Record, Region, Session, Slot, Space, Span, Ticket, Timeouts, Value,
    pdr::Service,
};
use qcom_fastrpc_model::{Model, ModelConfig, Port};
use sim::{DMA_BASE, Sim, SimDma};
pub(crate) type Host = Sim<Model>;
pub(crate) type Client<'a, 'r> = Controller<'a, 'r, SimDma<Model>>;
pub(crate) fn identity(space: Space) -> Identity {
    Identity {
        client: 91,
        secondary: false,
        space,
        access: Access {
            attach: true,
            static_process: true,
            dynamic: Some(Attributes::TRACE | Attributes::CRC),
            heap: true,
        },
    }
}
pub(crate) const fn config() -> Config {
    let gate = Bound::new(us(1000), us(20));
    Config {
        timeouts: Timeouts {
            send: gate,
            reply: gate,
            poll: Bound::new(us(20), us(1)),
        },
        ..Config::LINUX
    }
}
pub(crate) const fn span(region: usize, offset: usize, bytes: usize) -> Span {
    Span {
        region,
        offset,
        bytes,
    }
}
pub(crate) fn setup(
    cfg: Config,
    model: ModelConfig,
    heap: usize,
    run: impl FnOnce(&Host, &mut Client<'_, '_>),
) {
    services(cfg, model, heap, [None; 2], run);
}
pub(crate) fn services(
    cfg: Config,
    model: ModelConfig,
    heap: usize,
    services: [Option<Service>; 2],
    run: impl FnOnce(&Host, &mut Client<'_, '_>),
) {
    let s = Sim::new(
        Model::new(ModelConfig {
            protocol: cfg.protocol,
            ..model
        }),
        DMA_BASE,
    );
    let first = identity(model.space);
    let second = if cfg.protocol == Protocol::Downstream {
        Identity {
            secondary: true,
            ..first
        }
    } else {
        Identity {
            client: 93,
            ..first
        }
    };
    let bind = |id, service| match service {
        Some(s) => Session::new(id).watch(s),
        None => Session::new(id),
    };
    let sessions = &mut [bind(first, services[0]), bind(second, services[1])];
    let regions = &mut [
        Region::new(0, s.alloc(8192, 4096), Some(8)).with_alias(0xf000_0000),
        Region::new(0, s.alloc(4096, 4096), Some(9)),
        Region::new(0, s.alloc(heap, 4096), None),
        Region::new(
            1,
            s.alloc(4096, 4096),
            (services[1] != Some(Service::Audio)).then_some(8),
        ),
    ];
    let records = &mut [[Record::EMPTY; 32]; 4];
    let [one, two, three, four] = records;
    let slots = &mut [
        Slot::new(0, s.alloc(8192, 4096), one),
        Slot::new(0, s.alloc(8192, 4096), two),
        Slot::new(0, s.alloc(8192, 4096), three),
        Slot::new(1, s.alloc(8192, 4096), four),
    ];
    let mut c = Controller::new(
        Buffers {
            sessions,
            regions,
            slots,
        },
        cfg,
    )
    .unwrap();
    c.start(&s).unwrap();
    run(&s, &mut c);
}
pub(crate) fn test(run: impl FnOnce(&Host, &mut Client<'_, '_>)) {
    setup(config(), ModelConfig::default(), 4096, run);
}
pub(crate) fn wait(s: &Host, c: &mut Client<'_, '_>, ticket: Ticket) -> Value {
    s.run_within(ms(5), c.wait(&mut Port(s), s, ticket))
        .expect("wait hung")
        .unwrap()
        .result()
        .unwrap()
}
pub(crate) fn run(s: &Host, c: &mut Client<'_, '_>, i: usize, op: Operation<'_>) -> Value {
    let t = c.begin(i, 17, op).unwrap();
    let value = wait(s, c, t);
    assert_eq!(c.retire(t).unwrap().result(), Ok(value));
    value
}
pub(crate) fn attach(s: &Host, c: &mut Client<'_, '_>) {
    assert_eq!(
        run(s, c, 0, Operation::Attach(Domain::Root)),
        Value::Attached(Domain::Root)
    );
}
pub(crate) fn close(s: &Host, c: &mut Client<'_, '_>) {
    assert_eq!(run(s, c, 0, Operation::Release), Value::Released);
    c.stop(s).unwrap();
}
pub(crate) fn echo(c: &mut Client<'_, '_>, i: usize, b: &[u8]) -> Ticket {
    let inputs = [Input::Copy(b)];
    let outputs = [Output::Copy(b.len())];
    c.begin(
        i,
        5,
        Operation::Invoke(Method::new(33, 7, &inputs, &outputs)),
    )
    .unwrap()
}
