//! Round-trip a split-output frame in each protection mode.
use hw::{BusAddr, DmaBuffer, Segment};
use qcom_vidc::{
    Buffers, Class, Config, ContextBanks, Controller, Decoder, Event, Input, Instance, Operation,
    Pixel, Policy, Request, Settings, Setup, Storage, Work,
    transport::{SCRATCH_WORDS, SHARED},
};
use qcom_vidc_model::{Model, Picture, Port as Resources, Power};
use sim::{DMA_BASE, Sim};
use vidc_hfi::Flags;
use video::{Allocation, Arena, Codec, Port, Protected, Rate, Session, Size, Span, Tag};

fn main() {
    exercise(false);
    exercise(true);
}
fn exercise(protected: bool) {
    let sim = Sim::new(Model::default(), DMA_BASE);
    // Explicitly authorize exactly the allocations accessible to the firmware.
    let allocate = |n: usize| {
        let d = sim.alloc(n, 4096);
        sim.with_device(|m, _| m.map(&d));
        d
    };
    let mut scratch = vec![0; SCRATCH_WORDS];
    let queues = Buffers {
        shared: allocate(SHARED),
        scratch: &mut scratch,
    };
    let policy = Policy {
        rates: &[80_000_000, 300_000_000],
        peak: 2_000_000_000,
    };
    let mut core =
        Controller::<_, _, 1, 4, Allocation<_, _>>::new(sim.mmio(), queues, Config::new(policy))
            .unwrap();
    let pool = |base| Arena::new(Segment::new(BusAddr(base), 0x0100_0000)).unwrap();
    let secure = Work {
        bitstream: pool(0x0400_0000),
        pixel: pool(0x0200_0000),
        nonpixel: pool(0x0100_0000),
    };
    if protected {
        let banks = ContextBanks::new(pool(DMA_BASE.0), secure).unwrap();
        core.bind_contexts(banks).unwrap();
        sim.with_device(|m, _| m.expect_contexts(banks));
    }
    let mut power = Power::default();
    let mut port = Resources {
        sim: &sim,
        power: &mut power,
    };
    sim.run(core.start(&sim, &mut port)).unwrap();

    let mut setup = Setup::decoder(
        Codec::H264,
        Size {
            width: 128,
            height: 128,
        },
        Pixel::Nv12,
        Rate::new(30, 1).unwrap(),
    );
    setup.settings = Settings::Decode(Decoder {
        input_limit: 4096,
        ..Decoder::default()
    });
    let [src, dst] = setup.capacities().unwrap();
    let stream = if protected {
        // A real allocator returns a device-only lease and maps its
        // assigned pages in the CP bank for this payload class.
        let lease = |class: Class, offset: u64, len: u32| {
            let bank = secure.get(class).segment();
            let window = Arena::new(Segment::new(bank.addr.offset(offset), len)).unwrap();
            let backing = sim.alloc(len as usize, 4096);
            sim.with_device(|m, _| m.translate(window, backing.bus_addr(), class));
            Allocation::Protected(Protected::new(backing, window))
        };
        let storage = Storage::new(
            allocate(4096),
            lease(Class::Bitstream, 0, src * 4),
            lease(Class::Pixel, 0, dst * 4),
        );
        let work = Work {
            bitstream: lease(Class::Bitstream, 1 << 22, 8192),
            pixel: lease(Class::Pixel, 1 << 22, 1 << 20),
            nonpixel: lease(Class::NonPixel, 0, 8192),
        };
        Instance::protected(storage, work, setup)
    } else {
        let storage = Storage::new(
            allocate(1 << 20),
            allocate(src as usize * 4),
            allocate(dst as usize * 4),
        );
        Instance::new(storage.map_frames(Allocation::Mapped), setup)
    };
    let id = core.register(stream.unwrap()).unwrap();
    for op in [
        Operation::Open,
        Operation::Configure,
        Operation::Load,
        Operation::Start,
    ] {
        sim.run(core.execute(&sim, id, op, |_| {})).unwrap();
    }
    let plan = *core.instance(id).unwrap().memory().unwrap();
    assert_eq!(plan.dpb.count, 4);
    let mut session = core.session(id).unwrap();
    let mut input = session.frames(Port::Input);
    let area = plan.input.slot(input.state().arena(), 0).unwrap();
    let source = input.reserve(area, Tag::new(1, 1000)).unwrap();
    if !protected {
        input.write(&sim, source, 0, b"sample").unwrap();
    }
    let mut output = session.frames(Port::Output);
    let area = plan.output.slot(output.state().arena(), 0).unwrap();
    let destination = output.reserve(area, Tag::new(2, 0)).unwrap();

    // A model script supplies the result an actual codec would produce.
    sim.with_device(|m, _| {
        m.picture(
            id.raw(),
            Picture {
                data: b"pixels".to_vec(),
                ..Picture::default()
            },
        );
    });
    let input = Input {
        ticket: source,
        data: Span::prefix(6),
        flags: Flags::END,
    };
    core.enqueue(
        &sim,
        id,
        Request {
            input: Some(input),
            output: Some(destination),
        },
    )
    .unwrap();
    let mut private = false;
    let mut pixels = [0; 6];
    for _ in 0..3 {
        match sim.run(core.wait_next(&sim)).unwrap().event {
            Event::Input(t, status, _) => {
                assert!(status.ok() && t == source);
                core.session(id)
                    .unwrap()
                    .frames(Port::Input)
                    .release(t)
                    .unwrap();
            }
            Event::Private(0) => private = true,
            Event::Output(t, status, frame) => {
                assert!(status.ok() && t == destination);
                assert_eq!((frame.stream, frame.filled), (1, 6));
                let mut session = core.session(id).unwrap();
                let mut output = session.frames(Port::Output);
                if protected {
                    assert_eq!(
                        output.read(&sim, t, 0, &mut pixels),
                        Err(video::Error::Ownership)
                    );
                } else {
                    output.read(&sim, t, 0, &mut pixels).unwrap();
                }
                output.release(t).unwrap();
            }
            event => panic!("unexpected {event:?}"),
        }
    }
    assert!(private);
    if !protected {
        assert_eq!(&pixels, b"pixels");
    }
    for op in [Operation::Stop, Operation::Release, Operation::End] {
        sim.run(core.execute(&sim, id, op, |_| {})).unwrap();
    }
    let storage = core.unregister(id).unwrap().into_parts();
    assert_eq!(storage.1.is_some(), protected);
    sim.run(core.stop(&sim, &mut port)).unwrap();
    sim.with_device(|m, _| {
        assert!(m.violation().is_none());
        if protected{assert_eq!(m.samples()[0].data,b"");}else{assert_eq!(m.samples()[0].data,b"sample");}
        println!(
            "AR50 Lite completed {} commands and {} interrupts, returned {} bytes (protected={protected})",
            m.commands().len(),
            m.interrupts(),
            pixels.len()
        );
        m.unmap_all();
    });
    drop((core.into_buffers(), storage));
}
