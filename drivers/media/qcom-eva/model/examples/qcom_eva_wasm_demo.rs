//! Run two frames of a chain and close the session, against the model.
use qcom_eva::{
    Access, Buffer, Buffers, Config, Controller, Event, Feature, Instance, Kind, Operation,
    Request, SCRATCH_WORDS, SHARED, Setup, Span, Storage,
};
use qcom_eva_model::{Model, PREFIX, Port, Power, payload};
use sim::{DMA_BASE, Sim};

fn main() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let allocate = |bytes: usize, align: u64| {
        let d = sim.alloc(bytes, align);
        sim.with_device(|m, _| m.map(&d));
        d
    };
    let mut scratch = vec![0; SCRATCH_WORDS];
    let mut core = Controller::<_, _, 1, 16>::new(
        sim.mmio(),
        Buffers {
            shared: allocate(SHARED, 1 << 20),
            scratch: &mut scratch,
        },
        Config::canoe_v2(4_000_000_000, 0x2_0850),
    )
    .unwrap();
    let mut power = Power::default();
    let mut provider = Port {
        sim: &sim,
        power: &mut power,
    };
    sim.run(core.start(&sim, &mut provider)).unwrap();

    let setup = Setup::default();
    let storage = Storage {
        scratch: allocate(setup.scratch_bytes().unwrap() as usize, 4096),
        data: allocate(4096, 4096),
    };
    let instance = Instance::new(storage, setup).unwrap();
    let id = core.register(&mut Some(instance)).unwrap();
    for op in [Operation::Open, Operation::Start] {
        sim.run(core.execute(&sim, id, op, |_, _| {})).unwrap();
    }
    let view = core.instance_mut(id).unwrap();
    view.write(&sim, 0, b"HAL").unwrap();
    // Each frame of the model adds one to every byte.
    let words = payload(&[false, true]);
    for step in 0..2 {
        let range = |n: u32, access| {
            let span = Span::new(n * 256, 3);
            Some(Buffer { span, access })
        };
        let buffers = [range(step, Access::Read), range(step + 1, Access::Write)];
        let request = Request {
            kind: Kind::Frame(Feature::Warp),
            stream: 0,
            transaction: step.into(),
            payload: &words,
            buffers: &buffers,
            at: PREFIX,
        };
        let job = core.submit(&sim, id, request).unwrap();
        let (_, event) = sim.run(core.wait_next(&sim)).unwrap();
        assert!(matches!(event, Event::Reply(r) if r.job == job && r.error == 0));
    }
    let mut result = [0; 3];
    let view = core.instance(id).unwrap();
    view.read(&sim, 512, &mut result).unwrap();
    assert_eq!(&result, b"JCN");
    for op in [Operation::Stop, Operation::Close] {
        sim.run(core.execute(&sim, id, op, |_, _| {})).unwrap();
    }
    sim.run(core.stop(&sim, &mut provider)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.violation(), None);
        assert!(m.unpowered());
    });
    println!("ran 2 frames and returned all power");
}
