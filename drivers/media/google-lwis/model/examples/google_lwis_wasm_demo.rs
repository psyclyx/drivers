//! One-shot event subscription, successive RAW10 captures and packet DMA.
use google_lwis::{
    Block, Buffer, Check, Config, Controller, Direction, Entry, Guard, Register, Response,
    Snapshot, Width,
};
use google_lwis_model::{ADDRESS, BANKS, DONE, GO, LENGTH, LwisModel, ModelConfig, SIZE};
use hw::time::ms;
use lwis::{Broker, Control, EventId, Tracker};
use sim::{DMA_BASE, Sim};

fn capture() {
    use google_lwis::{
        Bank,
        zuma::capture::{Channel, Completion, Layout, Packing, Port, Raw10, Stream},
    };
    use google_lwis_model::capture::{Core, block};
    use hw::{Bound, time::us};
    let s = Sim::new(Core::default(), DMA_BASE);
    let port = Port::image(1).unwrap();
    let map = Layout::new(0, 0, &[port]).unwrap();
    let mut banks = [Bank::EMPTY; 6];
    let mut bits = [0; 6];
    let io = Controller::new(
        [block(s.mmio())],
        &mut bits,
        Config::new(6, map.banks(&mut banks).unwrap()),
    )
    .unwrap();
    let source = 2;
    let mode = Raw10::new(source, 4, 2, Packing::Packed).unwrap();
    let surface = mode.surface(0).unwrap();
    let images = core::array::from_fn(|_| {
        let d = s.alloc(surface.bytes().unwrap(), 64);
        s.with_device(|m, _| m.map(&d));
        let image = Buffer::new(d, Direction::FromDevice).unwrap();
        Channel::new(port, map.image_pointer(port).unwrap(), image, surface).unwrap()
    });
    let mut c = Stream::new(io, map, images).unwrap();
    c.start(&s).unwrap();
    s.run(c.prepare_raw10(&s, ms(1))).unwrap();
    c.submit_raw10(&s, mode, &mut [Entry::Ignore; Raw10::ENTRIES])
        .unwrap();
    let mut scratch = [Snapshot::EMPTY; 6];
    for index in 0..2 {
        if index == 1 {
            c.drain().unwrap();
        }
        let second = [2 + index, 4, 6, 8, 0xe4];
        s.with_device(|m, _| m.image(source, [&[1, 3, 5, 7, 0x39][..], &second[..]]));
        let Completion::Frame(f) = s
            .run(c.finish(&s, &mut scratch, Bound::new(ms(1), us(5))))
            .unwrap()
        else {
            panic!()
        };
        let mut row = [0; 5];
        c.read(&s, f, surface.pitch as usize, &mut row).unwrap();
        assert_eq!(row, second);
        println!("CSIS_CORE frame {} returned row {row:?}", f.serial());
        c.release(f).unwrap();
    }
    c.stop(&s).unwrap();
}

fn process() {
    use google_lwis::{
        Bank,
        zuma::{
            map::Region,
            processing::{Binding, Completion, MAX, Patch, Processor, Role, Scale, Slot, Stage},
        },
    };
    use google_lwis_model::processing::{Model, ModelConfig, Operand, block, launch};
    use hw::{Bound, time::us};

    // Only the synthetic engine understands these packet fields.
    let stage = Stage::Gse {
        core: Region::block(0),
        outputs: Scale::WDMA0,
        command: true,
    };
    let image = |role, low| Operand {
        role,
        binding: Binding::Indirect(Patch {
            low,
            high: Some(low + 4),
            shift: 0,
        }),
        bytes: 8,
    };
    let ops = [
        image(Role::Input, 0),
        image(Role::Output, 8),
        Operand::direct(3, Role::Command, 32),
    ];
    let mut cfg = ModelConfig::new(stage);
    cfg.operands.extend(ops);
    let mut model = Model::new(cfg).unwrap();
    model.forward(0, 1).unwrap();
    let s = Sim::new(model, DMA_BASE);
    let mut banks = [Bank::EMPTY; MAX];
    let mut masks = [0; MAX];
    let cfg = Config::new(12, stage.banks(&mut banks).unwrap());
    let io = Controller::new([block(s.mmio())], &mut masks, cfg).unwrap();
    let slots = ops.map(|op| {
        let d = s.alloc(64, 64);
        s.with_device(|m, _| m.map(&d));
        let direction = if op.role == Role::Output {
            Direction::FromDevice
        } else {
            Direction::ToDevice
        };
        Slot::new(
            op.role,
            op.binding,
            Buffer::new(d, direction).unwrap(),
            0,
            op.bytes,
        )
        .unwrap()
    });
    let mut c = Processor::new(io, stage, slots).unwrap();
    c.start(&s).unwrap();
    let input = [7, 6, 5, 4, 3, 2, 1, 0];
    c.input(&s, 0, 0, &input).unwrap();
    let mut entries = [Entry::Ignore; 7];
    entries[c.prefix()] = launch();
    c.submit(&s, &mut entries, &mut [0; 32]).unwrap();
    let Completion::Frame(frame) = s.run(c.finish(&s, Bound::new(ms(1), us(5)))).unwrap() else {
        panic!("unexpected program abort")
    };
    let mut output = [0; 8];
    c.read(&s, frame, 1, 0, &mut output).unwrap();
    assert_eq!(output, input);
    c.stop(&s).unwrap();
    println!(
        "google-lwis packet frame {} returned {output:?}",
        frame.serial()
    );
}

fn main() {
    capture();
    process();
    let s = Sim::new(LwisModel::new(ModelConfig::default()), DMA_BASE);
    let d = s.alloc(128, 64);
    s.with_device(|m, _| m.map(&d));
    let mut img = Buffer::new(d, Direction::Bidirectional).unwrap();
    let mut votes = [0; 5];
    let block = Block::new(s.mmio(), SIZE, Width::W32, Guard::present(0));
    let id = EventId::irq(9, 0);
    let mut c = Controller::new([block], &mut votes, Config::new(9, &BANKS)).unwrap();
    c.start(&s).unwrap();
    let mut rows = [Tracker::new(id)];
    let mut broker = Broker::new(9, &mut rows).unwrap();
    broker
        .set(&mut c.source(&s), id, 8, Control::ONCE | Control::QUEUE)
        .unwrap();
    img.write(&s, 4, &[0, 1, 2, 3]).unwrap();
    let region = img.publish(&s, 4, 4).unwrap();
    let addr = region.address().0.to_le_bytes();
    let reg = |off| Register::dword(0, off);
    let entries = [
        Entry::WriteBatch {
            start: reg(ADDRESS),
            data: &addr,
            fixed: false,
        },
        Entry::Write(reg(LENGTH), 4),
        Entry::Write(reg(GO), 1),
        Entry::Poll {
            check: Check::new(reg(DONE), 3, 1),
            timeout: ms(1),
            short: true,
        },
    ];
    s.run(c.execute(&s, &entries, &mut Response::empty()))
        .unwrap();
    assert!(s.irq_asserted());
    let event = c
        .poll(&s, 0, &mut [Snapshot::EMPTY])
        .unwrap()
        .next()
        .unwrap();
    let d = broker
        .emit(&mut c.source(&s), event.id, s.now(), event.overflow)
        .unwrap();
    assert!(d.queued(8));
    assert!(!broker.enabled(id).unwrap());
    img.complete(&s).unwrap();
    let mut output = [0; 4];
    img.read(&s, 4, &mut output).unwrap();
    assert_eq!(output, [255, 254, 253, 252]);
    c.stop(&s).unwrap();
    println!("google-lwis event {:?} returned {output:?}", d.event);
}
