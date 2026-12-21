//! CPAS vote and power sequence, CDM event waits and actual image DMA.
use cdm::Dmi;
use csi2::Bayer;
use hw::{
    Window,
    time::{ms, us},
};
use qcom_cdm as dispatch;
use qcom_cdm_model as fabric;
use qcom_cpas as power;
use qcom_cpas_model as domain;
use qcom_ope::{
    Config, Controller, Frame, Pack, Plane, Port, Pp, Read, Stripe, Tuning, Unpack, Unsupported,
    Work, Write, regs,
};
use qcom_ope_model::{ModelConfig, OpeModel};
use sim::{DMA_BASE, Sim, regfile::DwordRegs};

fn stripe<'a>(src: u32, dst: u32, width: u16, left: u16) -> Stripe<'a> {
    let input = Read::new(Plane::new(src, width, 2, 8), Unpack::Plain8);
    let mut output = Write::new(Plane::new(dst, width, 2, 8), Pack::Plain8);
    output.x_init = left;
    Stripe::raw(Bayer::Rggb, input)
        .output(Port::VideoY, output)
        .unwrap()
}

#[test]
fn two_frame_batch_cannot_retire_until_final_hardware_idle() {
    let root = Sim::new(
        domain::CpasModel::new(domain::ModelConfig::default()),
        DMA_BASE,
    );
    let mut cpas = power::Controller::new(
        Window::new(root.mmio(), domain::TOP_BASE),
        root.mmio(),
        power::Config::default(),
    )
    .unwrap();
    let mut votes = power::Votes::new(
        [
            power::Node::Leaf {
                client: 0,
                parent: 2,
                factor: 0,
            },
            power::Node::Leaf {
                client: 1,
                parent: 2,
                factor: 0,
            },
            power::Node::Port {
                merge: power::Merge::Sum,
                factor: 1,
                peak: true,
            },
        ],
        power::Policy::LINUX,
    )
    .unwrap();
    for client in 0..2 {
        let rate = power::Bandwidth {
            camera: 8_000_000,
            average: 0,
            peak: 10_000_000,
        };
        votes
            .change(client, Some(2), &[power::Path { node: client, rate }])
            .unwrap()
            .commit();
    }
    assert_eq!(votes.plan().ports().next().unwrap().1.average, 16_000_000);
    root.run(cpas.start(&root)).unwrap();

    let bus = Sim::new(
        fabric::CdmModel::new(fabric::ModelConfig::default()),
        DMA_BASE,
    );
    let mut cfg = dispatch::Config::new(dispatch::Arbitration::RoundRobin, 2048);
    cfg.depths = [2, 0, 0, 0];
    let arena = bus.alloc(cfg.bytes().unwrap(), 64);
    let upload = bus.alloc(64, 64);
    bus.with_device(|m, _| {
        m.map(&arena);
        m.map(&upload);
    });
    let table = dispatch::Upload::table(upload, &[1, 2, 3, 4, 5, 6, 7, 8]).unwrap();
    let mut dispatcher = dispatch::Controller::new(bus.mmio(), arena, cfg).unwrap();
    bus.run(dispatcher.start(&bus)).unwrap();

    let s = Sim::new(OpeModel::new(ModelConfig::default()), DMA_BASE);
    let input = s.alloc(128, 64);
    let output = s.alloc(128, 64);
    s.with_device(|m, _| m.map(&input, &output));
    let mut ope = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    s.run(ope.start(&s)).unwrap();
    let source = core::array::from_fn::<u8, 32, _>(|i| i as u8);
    ope.write_input(0, &source).unwrap();

    let port = Pp::new(1, 0x80).unwrap();
    let tuning = [Tuning::Table {
        port,
        mode: Dmi::Word,
        select: 2,
        source: table.span(),
    }];
    let first = [stripe(0, 0, 4, 0), stripe(4, 0, 4, 4)];
    let second = [stripe(16, 32, 8, 0)];
    let mut frame = Frame::new(&second);
    frame.double = &tuning;
    assert_eq!(ope.submit(&s, frame), Err(Unsupported::Dmi.into()));
    let frames = [Frame::new(&first), frame];
    let work = Work::Batch(&frames);
    let mut words = [0; 512];
    let (job, ticket) = ope
        .submit_cdm(&s, work, &mut words, |w| {
            dispatcher.submit_with(&bus, dispatch::Fifo::F0, w, &[&table], true)
        })
        .unwrap()
        .unwrap();

    for i in 0..3 {
        bus.advance(us(50));
        let writes = bus.with_device(|m, _| m.take_writes());
        assert_eq!(writes.last().unwrap().addr as usize, regs::RD_GO.offset);
        assert_eq!(
            writes
                .iter()
                .filter(|w| w.addr as usize == regs::RD_GO.offset)
                .count(),
            1
        );
        s.with_device(|m, cx| {
            for w in writes {
                m.write_dword(cx, w.addr as usize, w.value);
            }
        });
        s.advance(ms(1));
        ope.poll(&s).unwrap();
        assert!(!ope.completed(job).unwrap());
        let event = s.with_device(|m, _| m.take_composite());
        assert_eq!(event, if i == 0 { 1 } else { 7 });
        bus.with_device(|m, _| m.composite(if i == 2 { 1 } else { event }));
    }
    bus.advance(us(50));
    dispatcher.poll(&bus).unwrap();
    assert!(!dispatcher.completed(ticket).unwrap());
    bus.with_device(|m, _| {
        let dmi = m.take_tables();
        assert_eq!(dmi.len(), 1);
        assert_eq!(dmi[0].addr, port.offset());
        assert_eq!(dmi[0].data, [1, 2, 3, 4, 5, 6, 7, 8]);
        m.composite(4);
    });
    bus.run(dispatcher.wait(&bus, ticket)).unwrap();
    ope.finish_cdm(&s, job).unwrap();
    assert!(ope.completed(job).unwrap());
    let mut data = [0; 16];
    ope.read_output(&s, job, 0, &mut data).unwrap();
    assert_eq!(data, source[..16]);
    ope.read_output(&s, job, 32, &mut data).unwrap();
    assert_eq!(data, source[16..]);
    ope.release(job).unwrap();

    bus.run(dispatcher.stop(&bus)).unwrap();
    s.run(ope.stop(&s)).unwrap();
    votes.change(0, None, &[]).unwrap().commit();
    root.run(cpas.stop(&root)).unwrap();
    votes.change(1, None, &[]).unwrap().commit();
    assert_eq!(votes.plan().clients(), 0);
}
