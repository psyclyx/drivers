//! Protected CP contexts, secure monitor handoff and mixed sessions.
use super::*;
use hw::{BusAddr, Segment};
use qcom_vidc::{Change, Class, ContextBanks, Controller, Instance, Metadata, Storage, Work};
use qcom_vidc_model::Port as Platform;
use vidc_hfi::{Buffer, Requirement, property};
use video::{Allocation, Arena, Protected};

type Dma = SimDma<Model>;
type Frame = Allocation<Dma, Dma>;
type Stream = Instance<Dma, { common::SLOTS }, Frame>;
type Mixed<'a> = Core<'a, SimMmio<Model>, Frame>;

fn area(base: u32, len: u32) -> Arena {
    Arena::new(Segment::new(BusAddr(u64::from(base)), len)).unwrap()
}
fn banks() -> ContextBanks {
    ContextBanks::new(
        area(sim::DMA_BASE.0 as u32, 0x2000_0000),
        Work {
            nonpixel: area(0x1000, 0x0100_0000),
            pixel: area(0x0200_0000, 0x0400_0000),
            bitstream: area(0x0800_0000, 0x0400_0000),
        },
    )
    .unwrap()
}
fn controller<'a>(s: &World, scratch: &'a mut [u32]) -> Mixed<'a> {
    with_mmio(s, s.mmio(), scratch)
}
fn with_mmio<'a, M: hw::Mmio>(s: &World, mmio: M, scratch: &'a mut [u32]) -> Core<'a, M, Frame> {
    let mut config = cfg();
    config.trace = &[];
    let mut c = Controller::new(
        mmio,
        Buffers {
            shared: alloc(s, transport::SHARED),
            scratch,
        },
        config,
    )
    .unwrap();
    c.bind_contexts(banks()).unwrap();
    s.with_device(|m, _| {
        m.expect_contexts(banks());
        for kind in [Buffer::Scratch2, Buffer::Persist] {
            m.requirements().push(Requirement {
                kind,
                minimum: 1,
                host: 1,
                actual: 1,
                bytes: 4096,
                region: 4096,
                contiguous: false,
                alignment: 4096,
            });
        }
    });
    c
}
struct Owner {
    class: Class,
    window: Arena,
    dma: Dma,
}
impl Owner {
    fn map(self, s: &World) -> Frame {
        s.with_device(|m, _| m.translate(self.window, self.dma.bus_addr(), self.class));
        Allocation::Protected(Protected::new(self.dma, self.window))
    }
}
fn allocate(s: &World, setup: Setup, slot: u32) -> [Owner; 5] {
    let secure = banks().secure();
    let owner = |class: Class, offset: u32, len: u32| {
        let window = area(secure.get(class).base() + slot * 0x80_0000 + offset, len);
        let dma = s.alloc(len as usize, 4096);
        Owner { class, window, dma }
    };
    let decode = setup.mode().decoding();
    let [i, o] = setup.capacities().unwrap();
    [
        owner(
            if decode {
                Class::Bitstream
            } else {
                Class::Pixel
            },
            0,
            i * u32::from(setup.input_count),
        ),
        owner(
            if decode {
                Class::Pixel
            } else {
                Class::Bitstream
            },
            0,
            o * u32::from(setup.output_count),
        ),
        owner(Class::Bitstream, 0x40_0000, 16384),
        owner(
            Class::Pixel,
            0x40_0000,
            if setup.secondary() { 0x18_0000 } else { 16384 },
        ),
        owner(Class::NonPixel, 0x40_0000, 16384),
    ]
}
fn attach(s: &World, setup: Setup, owners: [Owner; 5]) -> Stream {
    let [input, output, bitstream, pixel, nonpixel] = owners.map(|owner| owner.map(s));
    let n = if setup.metadata.output() {
        0x10_0000
    } else {
        65536
    };
    Instance::protected(
        Storage::new(alloc(s, n), input, output),
        Work {
            bitstream,
            pixel,
            nonpixel,
        },
        setup,
    )
    .unwrap()
}
fn launch(s: &World, c: &mut Mixed<'_>, stream: Stream) -> Id {
    let id = c.register(stream).unwrap();
    for op in [Op::Open, Op::Configure, Op::Load, Op::Start] {
        issue(s, c, id, op);
    }
    id
}
fn detach(s: &World, c: &mut Mixed<'_>, id: Id) -> Stream {
    for op in [Op::Stop, Op::Release, Op::End] {
        issue(s, c, id, op);
    }
    c.unregister(id).unwrap()
}
fn submit(s: &World, c: &mut Mixed<'_>, id: Id, data: &[u8], extra: &[u8]) -> Request {
    let r = stage(s, c, id, 0);
    s.with_device(|m, _| {
        m.picture(
            id.raw(),
            Picture {
                data: data.to_vec(),
                extra: extra.to_vec(),
                ..Picture::default()
            },
        );
    });
    c.enqueue(s, id, r).unwrap();
    r
}
fn complete(s: &World, c: &mut Mixed<'_>, id: Id, request: Request, data: &[u8], extra: &[u8]) {
    let input = request.input.unwrap().ticket;
    let output = request.output.unwrap();
    let notice = s.run(c.wait_next(s)).unwrap();
    assert_eq!(notice.id, Some(id), "{notice:?}");
    assert!(
        matches!(notice.event,Event::Input(t,Status::NONE,_) if t==input),
        "{notice:?}"
    );
    let notice = s.run(c.wait_next(s)).unwrap();
    assert_eq!(notice.id, Some(id), "{notice:?}");
    assert!(
        matches!(notice.event,Event::Output(t,Status::NONE,d) if t==output && d.filled as usize==data.len())
    );
    let secure = c.instance(id).unwrap().is_protected();
    let mut view = c.session(id).unwrap();
    if !extra.is_empty() {
        let mut bytes = vec![0; extra.len()];
        assert_eq!(view.read_extra(s, output, &mut bytes), Ok(extra.len()));
        assert_eq!(bytes, extra);
    }
    let mut bytes = vec![0; data.len()];
    let result = view.frames(Port::Output).read(s, output, 0, &mut bytes);
    if secure {
        assert_eq!(result, Err(video::Error::Ownership));
        assert!(bytes.iter().all(|&view| view == 0));
    } else {
        result.unwrap();
        assert_eq!(bytes, data);
    }
    view.frames(Port::Input).release(input).unwrap();
    view.frames(Port::Output).release(output).unwrap();
}
fn owners(stream: Stream) -> [Dma; 5] {
    let (storage, work) = stream.into_parts();
    let w = work.unwrap();
    [
        storage.input,
        storage.output,
        w.bitstream,
        w.pixel,
        w.nonpixel,
    ]
    .map(|f| match f {
        Allocation::Protected(p) => p.into_inner(),
        Allocation::Mapped(_) => panic!("lost protection"),
    })
}

#[test]
fn pas_cp_grants_decode_and_reclaim() {
    use qcom_secure_buffer::{Config, Controller as Assign, Vm};
    use qcom_secure_buffer_model::Model as Monitor;
    use scm::memory::Region;
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = controller(&s, &mut scratch);
    let setup = Setup {
        metadata: Metadata::TIMESTAMP,
        ..decoder(Pixel::Nv12Ubwc)
    };
    let frames = allocate(&s, setup, 0);
    let regions = frames.each_ref().map(|o| {
        [Region {
            base: o.dma.bus_addr().0,
            size: o.dma.len() as u64,
        }]
    });
    let config = Config::LINUX;
    let initial = [config.grant(Vm::Host)];
    let targets = [
        Vm::Bitstream,
        Vm::Pixel,
        Vm::Bitstream,
        Vm::Pixel,
        Vm::NonPixel,
    ]
    .map(|v| [config.grant(v)]);
    let mut grants = Vec::new();
    for (index, region) in regions.iter().enumerate() {
        let mut model = Monitor::new(&s, region, &initial);
        let mut assignment = Assign::new(s.alloc(4096, 4096), region, &initial, config).unwrap();
        assert_eq!(targets[index][0].vmid, frames[index].class.vmid());
        s.run(assignment.assign(&mut model, &s, &targets[index]))
            .unwrap();
        assert!(!assignment.page_accessible(region[0].base));
        assert_eq!(model.firmware.grants(0), targets[index]);
        grants.push((assignment, model));
    }
    let image = qcom_pas_model::Firmware::new(0, true, b"test", 60);
    let mut slots = [mdt::Segment::EMPTY];
    let mut provider = pas::Provider::new(&s, &image, &mut slots);
    let stream = attach(&s, setup, frames);
    s.run(c.start(&s, &mut provider)).unwrap();
    assert_eq!(provider.monitor.calls, [banks().protection().request()]);
    let request = provider.monitor.calls[0];
    assert_eq!(request.command.id(), 0x0200_0c08);
    assert_eq!(
        &request.words()[..4],
        &[0, sim::DMA_BASE.0, 4096, 0x0100_0000]
    );
    assert!(provider.power.calls.windows(2).any(|steps| steps
        == [
            Step::Processor(Firmware::Boot),
            Step::Protect(banks().protection())
        ]));
    let id = launch(&s, &mut c, stream);
    let model = c.instance(id).unwrap().memory().unwrap();
    assert_eq!(model.persistent, 0);
    assert_eq!(
        model.protected_used,
        Some(Work {
            bitstream: 12288,
            pixel: 4096,
            nonpixel: 8192
        })
    );
    let meta = model.output.metadata.region(0).unwrap();
    assert!(banks().ordinary().offset(meta.addr).is_some());
    let region = submit(&s, &mut c, id, b"picture", b"timestamp");
    complete(&s, &mut c, id, region, b"picture", b"timestamp");
    let buffers = owners(detach(&s, &mut c, id));
    s.run(c.stop(&s, &mut provider)).unwrap();
    assert_eq!(s.with_device(|model, _| model.violation()), None);
    s.with_device(|model, _| model.unmap_all());
    for (index, (mut assignment, mut model)) in grants.into_iter().enumerate() {
        let dma = &buffers[index];
        assert_eq!(dma.bus_addr().0, regions[index][0].base);
        assert!(!assignment.page_accessible(dma.bus_addr().0));
        s.run(assignment.stop(&mut model, &s)).unwrap();
        assert!(assignment.page_accessible(dma.bus_addr().0));
        assert_eq!(model.firmware.grants(0), initial);
    }
    // Synthetic backing becomes CPU-visible only after all CP grants
    // are returned. This also verifies that FTB used the translated IOVA.
    let mut bytes = [0; 7];
    buffers[1].sync_for_cpu(0, bytes.len());
    buffers[1].read_bytes(0, &mut bytes);
    assert_eq!(&bytes, b"picture");
}

#[test]
fn scm_refusal_unwinds_pas_before_queue_handoff() {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = controller(&s, &mut scratch);
    let image = qcom_pas_model::Firmware::new(0, true, b"test", 60);
    let mut slots = [mdt::Segment::EMPTY];
    let mut p = pas::Provider::new(&s, &image, &mut slots);
    p.monitor.replies.push_back(Err(Kind::Device));
    assert!(matches!(
        s.run(c.start(&s, &mut p)),
        Err(Error::Device(Fault::Power(_)))
    ));
    assert_eq!(p.monitor.calls, [banks().protection().request()]);
    assert!(s.with_device(|m, _| m.commands().is_empty()));
    assert_eq!(s.with_device(|m, _| m.reg(r::UC_REGION_ADDR)), 0);
    s.run(c.stop(&s, &mut p)).unwrap();
    assert!(p.power.calls.contains(&Step::Processor(Firmware::Shutdown)));
}

#[test]
fn mixed_sessions_retain_domain_across_collapse() {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = controller(&s, &mut scratch);
    let mut history = Power::default();
    let mut p = Platform {
        sim: &s,
        power: &mut history,
    };
    s.run(c.start(&s, &mut p)).unwrap();
    let setup = encoder();
    let enc = launch(&s, &mut c, attach(&s, setup, allocate(&s, setup, 0)));
    let setup = decoder(Pixel::Nv12Ubwc);
    let storage = instance(&s, setup)
        .into_storage()
        .map_frames(Allocation::Mapped);
    let dec = launch(&s, &mut c, Instance::new(storage, setup).unwrap());
    assert_eq!(
        c.change(&s, enc, Change::Bitrate(35_000_001)),
        Err(Invalid::Parameters.into())
    );
    c.change(&s, enc, Change::Bitrate(35_000_000)).unwrap();
    let enc_request = submit(&s, &mut c, enc, b"video", b"");
    let dec_request = submit(&s, &mut c, dec, b"normal", b"");
    complete(&s, &mut c, enc, enc_request, b"video", b"");
    complete(&s, &mut c, dec, dec_request, b"normal", b"");
    s.with_device(|m, _| {
        assert_eq!(m.samples()[0].data, b"");
        assert!(m.samples()[1].data.starts_with(b"source"));
        for (id, mode) in [(enc, 1), (dec, 0)] {
            assert!(m.commands().iter().any(|q| q.opcode == Opcode::Set
                && q.fields == [id.raw(), 1, property::PARAM_SECURE_SESSION, mode]));
        }
    });
    s.run(c.suspend(&s, &mut p)).unwrap();
    s.run(c.resume(&s, &mut p)).unwrap();
    assert_eq!(next(&s, &mut c), Event::Prepared);
    let again = submit(&s, &mut c, enc, b"resume", b"");
    complete(&s, &mut c, enc, again, b"resume", b"");
    assert!(detach(&s, &mut c, enc).is_protected());
    assert!(!detach(&s, &mut c, dec).is_protected());
    s.run(c.stop(&s, &mut p)).unwrap();
    assert_eq!(
        history
            .calls
            .iter()
            .filter(|v| matches!(v, Step::Protect(_)))
            .count(),
        1
    );
    assert_eq!(s.with_device(|m, _| m.violation()), None);
}

#[test]
fn retained_vp9_images_pin_ordinary_metadata_too() {
    let sim = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut core = controller(&sim, &mut scratch);
    let mut history = Power::default();
    let mut platform = Platform {
        sim: &sim,
        power: &mut history,
    };
    sim.run(core.start(&sim, &mut platform)).unwrap();
    let setup = Setup {
        codec: Codec::Vp9,
        output_count: 9,
        metadata: Metadata::TIMESTAMP,
        ..decoder(Pixel::Nv12)
    };
    let id = launch(
        &sim,
        &mut core,
        attach(&sim, setup, allocate(&sim, setup, 0)),
    );
    let memory = core.instance(id).unwrap().memory().unwrap();
    let pixel = banks().secure().pixel;
    assert!(pixel.offset(memory.dpb.region(0).unwrap().addr).is_some());
    assert!(
        banks()
            .ordinary()
            .offset(memory.dpb_extra.region(0).unwrap().addr)
            .is_some()
    );
    frames::retain_vp9(&sim, &mut core, id);
    assert!(detach(&sim, &mut core, id).is_protected());
    sim.run(core.stop(&sim, &mut platform)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.violation()), None);
}
#[test]
fn cancelled_protection_halts_and_reinstalls_on_retry() {
    let sim = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut core = controller(&sim, &mut scratch);
    let expected = Step::Protect(banks().protection());
    let mut history = Power {
        stall: Some(expected),
        ..Power::default()
    };
    let mut platform = Platform {
        sim: &sim,
        power: &mut history,
    };
    assert!(
        sim.run_within(us(1000), core.start(&sim, &mut platform))
            .is_none()
    );
    assert_eq!(core.state(), State::Starting);
    sim.run(core.stop(&sim, &mut platform)).unwrap();
    assert!(
        platform
            .power
            .calls
            .windows(2)
            .any(|v| v == [expected, Step::Processor(Firmware::Shutdown)])
    );
    platform.power.stall = None;
    sim.run(core.start(&sim, &mut platform)).unwrap();
    assert_eq!(next(&sim, &mut core), Event::Version);
    sim.run(core.stop(&sim, &mut platform)).unwrap();
    assert_eq!(history.calls.iter().filter(|v| **v == expected).count(), 2);
    assert_eq!(sim.with_device(|m, _| m.violation()), None);
}

#[test]
fn iommu_model_rejects_a_miscategorized_private_mapping() {
    let sim = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut core = controller(&sim, &mut scratch);
    let mut history = Power::default();
    let mut platform = Platform {
        sim: &sim,
        power: &mut history,
    };
    sim.run(core.start(&sim, &mut platform)).unwrap();
    let setup = encoder();
    let mut owners = allocate(&sim, setup, 0);
    owners[2].class = Class::NonPixel;
    let id = core.register(attach(&sim, setup, owners)).unwrap();
    issue(&sim, &mut core, id, Op::Open);
    issue(&sim, &mut core, id, Op::Configure);
    assert_eq!(
        sim.run(core.execute(&sim, id, Op::Load, |_| {})),
        Err(Fault::Watchdog.into())
    );
    assert_eq!(
        sim.with_device(|m, _| m.violation()),
        Some("wrong DMA class")
    );
    sim.run(core.stop(&sim, &mut platform)).unwrap();
}

async fn protected_path(sim: &World, mmio: impl hw::Mmio) -> qcom_vidc::Result<()> {
    let mut scratch = [0; SCRATCH_WORDS];
    let mut core = with_mmio(sim, mmio, &mut scratch);
    let mut history = Power::default();
    let mut platform = Platform {
        sim,
        power: &mut history,
    };
    let setup = Setup {
        metadata: Metadata::FRAME_QP,
        ..encoder()
    };
    let id = core.register(attach(sim, setup, allocate(sim, setup, 0)))?;
    core.start(sim, &mut platform).await?;
    for op in [Op::Open, Op::Configure, Op::Load, Op::Start] {
        core.execute(sim, id, op, |_| {}).await?;
    }
    let request = stage(sim, &mut core, id, 0);
    sim.with_device(|m, _| {
        m.picture(
            id.raw(),
            Picture {
                data: b"stream".to_vec(),
                extra: b"result".to_vec(),
                ..Picture::default()
            },
        );
    });
    core.enqueue(sim, id, request)?;
    assert!(matches!(core.wait_next(sim).await?.event, Event::Input(..)));
    assert!(matches!(
        core.wait_next(sim).await?.event,
        Event::Output(..)
    ));
    let mut session = core.session(id)?;
    let ticket = request.output.unwrap();
    let mut bytes = [0; 6];
    assert_eq!(session.read_extra(sim, ticket, &mut bytes), Ok(6));
    assert_eq!(bytes, *b"result");
    session
        .frames(Port::Input)
        .release(request.input.unwrap().ticket)
        .unwrap();
    session.frames(Port::Output).release(ticket).unwrap();
    for op in [Op::Stop, Op::Release, Op::End] {
        core.execute(sim, id, op, |_| {}).await?;
    }
    let storage = core.unregister(id)?;
    core.stop(sim, &mut platform).await?;
    assert!(storage.is_protected());
    Ok(())
}
fn run(k: u64) -> u64 {
    use probe::{Faulty, Removal, audit};
    let sim = world();
    let removal = Removal::after(k);
    let registers = Faulty::new(sim.mmio(), &removal);
    let result = sim
        .run_within(hw::time::ms(500), protected_path(&sim, registers))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        assert_eq!(sim.with_device(|m, _| m.violation()), None);
        let records = sim.records();
        assert_eq!(audit::fences(&records, r::VIDC).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&records, r::VIDC).collect::<Vec<_>>(), []);
    } else if let Err(error) = result {
        assert_eq!(error, Error::Gone, "at {k}");
    } else {
        assert_eq!(removal.lost_reads(), 0, "missed removal after {k}");
    }
    removal.accesses()
}
#[test]
fn protected_audit() {
    assert!(run(u64::MAX) > 50);
}
#[test]
fn surprise_removal() {
    let n = run(u64::MAX);
    eprintln!("qcom_vidc protected removal over {n} accesses");
    for i in 0..=n {
        run(i);
    }
}
