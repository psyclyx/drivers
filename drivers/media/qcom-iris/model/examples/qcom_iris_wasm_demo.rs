//! Decode a header and two pictures, then drain, against the model.
use qcom_iris::{
    Buffers, Codec, Config, Controller, Decoder, End, Event, Instance, Operation, Port,
    SCRATCH_WORDS, SHARED, Sequence, Session, Setup, Size, Span, Storage, Tag,
};
use qcom_iris_model::{Item, Model, Port as Provider, Power};
use sim::{DMA_BASE, Sim};

fn main() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let allocate = |bytes: u32| {
        let d = sim.alloc(bytes as usize, 4096);
        sim.with_device(|m, _| m.map(&d));
        d
    };
    let mut scratch = vec![0; SCRATCH_WORDS];
    let mut core = Controller::<_, _, 1, 8>::new(
        sim.mmio(),
        Buffers {
            shared: allocate(SHARED as u32),
            scratch: &mut scratch,
        },
        Config::canoe_v2(8_000_000_000),
    )
    .unwrap();
    let mut power = Power::default();
    let mut provider = Provider {
        sim: &sim,
        power: &mut power,
    };
    sim.run(core.start(&sim, &mut provider)).unwrap();

    let limit = Size {
        width: 640,
        height: 480,
    };
    let setup = Setup::Decode(Decoder::new(Codec::Hevc, limit));
    let plan = setup.plan(2).unwrap();
    let step = plan.output.next_multiple_of(4096);
    let storage = Storage {
        work: allocate(plan.bytes()),
        input: allocate(plan.input * 2),
        output: allocate(step * 3),
    };
    let instance = Instance::new(storage, setup, 2).unwrap();
    let id = core.register(&mut Some(instance)).unwrap();
    // The scripted firmware sees this stream.
    let sequence = Sequence {
        width: 640,
        height: 480,
        luma: 8,
        chroma: 8,
        coded_frames: 1,
        outputs: 3,
        level: 3,
        ..Sequence::default()
    };
    sim.with_device(|m, _| {
        m.script(id.raw(), Item::picture(b"first").header(sequence));
        m.script(id.raw(), Item::picture(b"second"));
    });
    for op in [Operation::Open, Operation::Start(Port::Input)] {
        sim.run(core.execute(&sim, id, op, |_, _| {})).unwrap();
    }
    for slot in 0..2 {
        let mut view = core.session(id).unwrap();
        let mut frames = view.frames(Port::Input);
        let span = Span::new(slot * plan.input, plan.input);
        let ticket = frames
            .reserve(span, Tag::new(slot, u64::from(slot) * 33_333))
            .unwrap();
        frames.write(&sim, ticket, 0, b"stream").unwrap();
        core.queue_input(&sim, id, ticket, Span::prefix(6), false)
            .unwrap();
    }
    let mut pictures = Vec::new();
    loop {
        let (_, event) = sim.run(core.wait_next(&sim)).unwrap();
        match event {
            Event::Settings(format) => {
                let format = format.unwrap();
                println!("stream of {}x{}", format.size.width, format.size.height);
                sim.run(core.execute(&sim, id, Operation::Start(Port::Output), |_, _| {}))
                    .unwrap();
                for slot in 0..3 {
                    let mut view = core.session(id).unwrap();
                    let ticket = view
                        .frames(Port::Output)
                        .reserve(Span::new(slot * step, step), Tag::new(slot, 0))
                        .unwrap();
                    core.queue_output(&sim, id, ticket).unwrap();
                }
            }
            Event::Input(done) => {
                let mut view = core.session(id).unwrap();
                view.frames(Port::Input).release(done.ticket).unwrap();
            }
            Event::Output(done) if done.end == Some(End::Drain) => break,
            Event::Output(done) => {
                let mut data = vec![0; done.payload.len as usize];
                let mut view = core.session(id).unwrap();
                let mut frames = view.frames(Port::Output);
                frames.read(&sim, done.ticket, 0, &mut data).unwrap();
                frames.release(done.ticket).unwrap();
                pictures.push(data);
                if pictures.len() == 2 {
                    core.issue(&sim, id, Operation::Drain).unwrap();
                }
            }
            Event::Complete(_) => {}
            other => panic!("{other:?}"),
        }
    }
    assert_eq!(pictures, [&b"first"[..], b"second"]);
    sim.run(core.stop(&sim, &mut provider)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.violation(), None);
        assert!(m.unpowered());
    });
    println!("decoded {} pictures and returned all power", pictures.len());
}
