//! Confirm ownership of the shared RGBP detail DMA plane.
mod common;
use blit::{Address, Engine, Rect, Storage};
use blit_model::Sample;
use common::*;
use exynos_mcsc::{
    Detail, Error, Fault, Input, Invalid, Job, Output, State, Unsupported, events, regs,
};
use exynos_mcsc_model::Error as ModelError;

const TARGET: Output<'static> = Output {
    width: 40,
    height: 40,
    crop: Rect::from_size(40, 40),
    ..BASIC
};
const AT: Address = Address::new(1, 16);
fn shot(weight: u16) -> Job<'static> {
    let shape = Detail::new([16, 16], [40, 40]).unwrap();
    Job {
        id: 23,
        input: Input::recompose(shape, AT, weight),
        outputs: &[TARGET],
    }
}
fn stream() -> [Sample; 256] {
    [Sample::from_bytes([100, 128, 128, 255]); 256]
}

#[test]
fn live_and_detail_must_both_arrive() {
    for dma in [false, true] {
        let s = world();
        let mut c = host::<2>(&s, 2048, dma);
        let mut plane = [0x7f; 48 * 40];
        for (y, row) in plane.chunks_mut(48).enumerate() {
            row[..40].fill(if y == 3 { (-20_i8).cast_unsigned() } else { 12 });
        }
        c.buffers().write(AT, &plane).unwrap();
        for (weight, expected) in [(1024, [112, 80]), (512, [106, 90]), (0, [100, 100])] {
            let job = shot(weight);
            assert!(job.loader_bytes().unwrap() <= regs::LOADER_BYTES);
            let ticket = c.submit(&s, job).unwrap();
            assert_eq!(c.poll(&s), Ok(None));
            assert_eq!(c.buffers().busy(), 3);
            assert_eq!(c.buffers().write(AT, &[0]), Err(blit::Error::Busy));
            s.with_device(|m, _| m.feed_with_lines(16, 16, &stream(), 40).unwrap());
            let done = s.run(c.wait(&s)).unwrap();
            assert_eq!(done.ticket, ticket);
            let flags = events::Layout::V11.decode(done.events);
            assert!(flags.high_frequency && flags.djag);
            assert_eq!(c.buffers().busy(), 0);
            let pixels = read(&mut c, 0, 0, 48 * 40);
            for (y, row) in pixels.chunks(48).enumerate() {
                assert_eq!(row[..40], [expected[usize::from(y == 3)]; 40]);
            }
            s.with_device(|m, _| {
                assert_eq!(m.error(), None);
                assert_eq!(m.word(regs::DJAG), 0x403);
                assert_eq!(m.word(regs::RECOM_CTRL), 1);
                assert_eq!(m.word(regs::HF), 1);
            });
        }
        c.submit(&s, job()).unwrap();
        let flags = events::Layout::V11.decode(s.run(c.wait(&s)).unwrap().events);
        assert!(!flags.high_frequency && !flags.djag);
        s.with_device(|m, _| {
            assert_eq!(m.word(regs::DJAG), 0);
            assert_eq!(m.word(regs::RECOM_CTRL), 0);
            assert_eq!(m.word(regs::HF), 0);
        });
    }
}

#[test]
fn incomplete_lines_keep_both_images_pinned() {
    let s = world();
    let mut c = bring_up(&s);
    for lines in [0, 39, 41] {
        let ticket = c.submit(&s, shot(1024)).unwrap();
        s.with_device(|m, _| m.feed_with_lines(16, 16, &stream(), lines).unwrap());
        assert!(matches!(
            s.run(c.wait(&s)),
            Err(Error::Device(Fault::Queue(_)))
        ));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.pending(), Some(ticket));
        assert_eq!(c.buffers().busy(), 3);
        s.with_device(|m, _| assert_eq!(m.error(), Some(ModelError::Detail)));
        s.run(c.recover(&s)).unwrap();
        assert_eq!(c.buffers().busy(), 0);
    }
}

#[test]
fn reject_unrepresentable_or_aliased_detail_before_publication() {
    let s = world();
    let mut c = bring_up(&s);
    assert_eq!(c.submit(&s, shot(4096)), Err(Invalid::Weight.into()));
    let mut j = shot(4095);
    j.input.width = 18;
    assert_eq!(c.submit(&s, j), Err(Invalid::Geometry.into()));
    j.input.width = 16;
    j.input.mono = true;
    assert_eq!(c.submit(&s, j), Err(Unsupported::Format.into()));
    let outputs = [Output {
        buffers: &[Storage::one(0), Storage::one(1)],
        ..TARGET
    }];
    let j = Job {
        outputs: &outputs,
        ..shot(1024)
    };
    assert_eq!(c.submit(&s, j), Err(Invalid::Count.into()));
    for at in [
        Address::base(0),
        Address::new(1, 7),
        Address::new(1, 8192 - 1888),
    ] {
        let mut j = shot(4095);
        j.input = Input::recompose(Detail::new([16, 16], [40, 40]).unwrap(), at, 2048);
        assert!(matches!(
            c.submit(&s, j),
            Err(Error::Invalid(Invalid::Buffer(_)))
        ));
        assert_eq!(c.pending(), None);
        assert_eq!(c.buffers().busy(), 0);
    }
}

#[test]
fn shifted_reader_events_gate_real_work_and_failures() {
    use exynos_mcsc::{Compatible, Controller};
    use exynos_mcsc_model::{Model, ModelConfig};
    let mut config = ModelConfig::default();
    config.queue.version = regs::VERSION + 6;
    let map = Compatible {
        version: config.queue.version,
        interrupts: events::Layout::WithImageReader,
    };
    let s = sim::Sim::new(
        Model::with_interrupts(config, map.interrupts),
        hw::BusAddr(0x5000_0000),
    );
    let mut wrong = Controller::new(s.mmio(), cfg(), allocate::<2>(&s, 2048), None).unwrap();
    assert_eq!(
        s.run(wrong.start(&s)),
        Err(Unsupported::Version(map.version).into())
    );
    let mut c =
        Controller::with_compatible_map(s.mmio(), cfg(), map, allocate::<2>(&s, 2048), None)
            .unwrap();
    assert_eq!(c.compatible_map(), map);
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.interrupts(), map.interrupts);
        assert_eq!(m.word(pablo_cmdq::regs::INT_REQ_INT1_ENABLE), 0xffff_fdff);
        m.feed_with_lines(16, 16, &stream(), 40).unwrap();
    });
    c.submit(&s, shot(0)).unwrap();
    let done = s.run(c.wait(&s)).unwrap();
    assert_eq!(done.events.auxiliary & 0xf, 0xc);
    let events = map.interrupts.decode(done.events);
    assert!(events.high_frequency && !events.image && events.djag && events.dma == 1);
    let ticket = c.submit(&s, shot(0)).unwrap();
    s.with_device(|m, _| m.feed(16, 16, &stream()).unwrap());
    assert!(matches!(
        s.run(c.wait(&s)),
        Err(Error::Device(Fault::Queue(_)))
    ));
    assert_eq!(c.events().auxiliary, 1 << 8);
    assert!(c.active(ticket));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn only_the_active_detail_reader_lends_one_bounded_producer_view() {
    use hw::DmaBuffer;
    let s = world();
    let mut c = bring_up(&s);
    let base = c.buffers().region(1).unwrap().addr;
    let ticket = c.submit(&s, shot(1024)).unwrap();
    let view = c.detail_input(ticket).unwrap();
    assert_eq!(view.bus_addr(), base.offset(16));
    assert_eq!(view.len(), 48 * 40);
    assert_eq!(view.offset(), 16);
    assert_eq!(c.detail_input(ticket).err(), Some(Invalid::Detail.into()));
    assert_eq!(c.buffers().read(AT, &mut [0]), Err(blit::Error::Busy));
    s.with_device(|m, _| m.feed_with_lines(16, 16, &stream(), 40).unwrap());
    s.run(c.wait(&s)).unwrap();
    assert_eq!(
        c.detail_input(ticket).err(),
        Some(Invalid::Buffer(blit::Error::Stale).into())
    );
    let plain = c.submit(&s, job()).unwrap();
    assert_eq!(c.detail_input(plain).err(), Some(Invalid::Detail.into()));
    s.run(c.wait(&s)).unwrap();
    let other = c.submit(&s, shot(1024)).unwrap();
    assert_eq!(
        c.detail_input(ticket).err(),
        Some(Invalid::Buffer(blit::Error::Stale).into())
    );
    assert_eq!(c.detail_input(other).unwrap().len(), 48 * 40);
    s.run(c.stop(&s)).unwrap();
}
