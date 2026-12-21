//! Device ownership, interrupts, transport and reset.
mod common;
use blit::{Address, Engine};
use blit_model::Sample;
use common::*;
use exynos_mcsc::{
    Controller, Error, Fault, Input, Invalid, Job, Output, State, Unsupported, Wait, events,
    regs as r,
};
use exynos_mcsc_model::{Fault as Inject, ModelConfig};
use hw::{BusAddr, DmaBuffer, dma::HostDma, time::us};
use pablo_cmdq::{self as q, Masks};

#[test]
fn transport_and_lease_lifetime() {
    for dma in [false, true] {
        let s = world();
        let mut c = host::<2>(&s, 512, dma);
        let t = c.submit(&s, job()).unwrap();
        assert!(c.active(t));
        assert_eq!(c.buffers().busy(), 1);
        assert_eq!(
            c.submit(&s, job()),
            Err(Invalid::Buffer(blit::Error::Busy).into())
        );
        assert_eq!(
            c.buffers().read(Address::base(0), &mut [0]),
            Err(blit::Error::Busy)
        );
        c.buffers().write(Address::base(1), &[77]).unwrap();
        let done = s.run(c.wait(&s)).unwrap();
        assert_eq!(done.ticket, t);
        assert_eq!((done.id, done.count), (123, 1));
        assert_eq!(done.events.pipeline & q::regs::C_LOADER_END != 0, dma);
        assert_eq!(done.events, c.events());
        assert!(!c.active(t));
        assert_eq!(read(&mut c, 0, 0, 256), (0..=255u8).collect::<Vec<_>>());
        assert_eq!(read(&mut c, 1, 0, 1), [77]);
        s.with_device(|m, _| {
            assert_eq!(m.error(), None);
            assert_eq!(
                usize::from(m.done()[0].headers) * 80,
                if dma {
                    job().loader_bytes().unwrap()
                } else {
                    0
                }
            );
            assert_eq!(m.word(r::MONO), 0);
            assert_eq!(m.word(r::FIFO_CONFIG), 0x61);
            assert_eq!(m.word(r::FIFO_INTERVALS), 45);
            assert_eq!(m.word(r::FRO), 0);
            assert_eq!(m.word(r::WRITE), 1);
            assert_eq!(m.word(r::SUB_FRAME), 1);
        });
        s.run(c.stop(&s)).unwrap();
        assert_eq!(c.state(), State::Stopped);
        let ([first, second], loader) = c.into_buffers();
        assert_ne!(first.bus_addr(), second.bus_addr());
        assert_eq!(dma, loader.is_some());
    }
}
#[test]
fn fifo_waits_for_each_batch_member_and_retires_on_final_irq() {
    let s = world();
    let mut c = bring_up(&s);
    let irq = c.irq_handle();
    let storage = [ONE[0], TWO[0]];
    let outputs = [Output {
        buffers: &storage,
        ..BASIC
    }];
    let work = Job {
        id: 341,
        input: Input::new(16, 16),
        outputs: &outputs,
    };
    let ticket = c.submit(&s, work).unwrap();
    assert_eq!(c.buffers().busy(), 3);
    for n in 0..2 {
        s.advance(us(88));
        assert_eq!(c.poll(&s), Ok(None));
        s.with_device(|m, _| {
            assert_eq!(m.queued(), 0);
            assert_eq!(m.done().len(), n);
            m.feed(
                16,
                16,
                &[Sample::from_bytes([24 + n as u8, 128, 128, 255]); 256],
            )
            .unwrap();
        });
        s.advance(us(70));
        assert!(c.active(ticket));
        let snap = irq.take_irq().unwrap().unwrap();
        let done = c.on_irq(&s, snap).unwrap();
        if n == 0 {
            assert_eq!(done, None);
        } else {
            let done = done.unwrap();
            assert_eq!(done.ticket, ticket);
            assert_eq!((done.id, done.count), (341, 2));
            assert_eq!(events::Layout::V11.decode(done.events).dma, 1);
        }
    }
    assert_eq!(c.buffers().busy(), 0);
    assert_eq!(read(&mut c, 0, 0, 256), [24; 256]);
    assert_eq!(read(&mut c, 1, 0, 256), [25; 256]);
    s.with_device(|m, _| {
        assert_eq!(m.word(r::FRO), 1);
        assert_eq!(m.word(r::SUB_FRAME), 3);
        assert_eq!(
            m.done()
                .iter()
                .map(|v| (v.index, v.groups))
                .collect::<Vec<_>>(),
            [(0, 1), (1, 2)]
        );
    });
    c.submit(&s, job()).unwrap();
    s.run(c.wait(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.word(r::FRO), 0));
    s.run(c.stop(&s)).unwrap();
}
#[test]
fn timeout_cancel_and_reset_keep_writeback_pinned() {
    let s = world();
    let mut c = bring_up(&s);
    s.with_device(|m, _| m.inject(Inject::Stall));
    let t = c.submit(&s, job()).unwrap();
    assert_eq!(s.run_within(us(9), c.wait(&s)), None);
    assert!(matches!(
        s.run(c.wait(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    assert!(c.active(t));
    assert_eq!(s.run_within(us(1), c.stop(&s)), None);
    assert_eq!(c.state(), State::Resetting);
    assert_eq!(c.buffers().busy(), 1);
    s.with_device(|m, _| m.inject(Inject::Reset));
    assert!(s.run(c.recover(&s)).is_err());
    assert_eq!(c.pending(), Some(t));
    s.with_device(|m, _| m.inject(Inject::Recover));
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.buffers().busy(), 0);
    let other = c.submit(&s, job()).unwrap();
    assert_ne!(t, other);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.pending(), None);
}

#[test]
fn a_fault_wins_over_frame_end() {
    let s = world();
    let mut c = bring_up(&s);
    for f in [
        Inject::Loader,
        Inject::Identity(4),
        Inject::Completion(Masks {
            auxiliary: 1 << 8,
            ..Masks::default()
        }),
        Inject::Completion(Masks {
            pipeline: 1 << 28,
            ..Masks::default()
        }),
    ] {
        s.with_device(|m, _| m.inject(f));
        let ticket = c.submit(&s, job()).unwrap();
        assert!(matches!(
            s.run(c.wait(&s)),
            Err(Error::Device(Fault::Queue(_)))
        ));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.pending(), Some(ticket));
        s.run(c.recover(&s)).unwrap();
        assert_eq!(c.buffers().busy(), 0);
    }
}
#[test]
fn lost_device_and_pending_mapping() {
    let s = world();
    let mut c = bring_up(&s);
    let ticket = c.submit(&s, job()).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert!(c.active(ticket));
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
    assert_eq!(c.submit(&s, job()), Err(Error::Gone));
}

#[test]
fn invalid_work_never_reaches_the_queue() {
    let s = world();
    let size = job().loader_bytes().unwrap();
    let mut c = Controller::new(
        s.mmio(),
        cfg(),
        allocate::<2>(&s, 256),
        Some(arena(&s, size - 1)),
    )
    .unwrap();
    assert_eq!(c.submit(&s, job()), Err(Invalid::State.into()));
    s.run(c.start(&s)).unwrap();
    let before = s.records().len();
    assert_eq!(
        c.submit(&s, job()),
        Err(Invalid::Queue(q::Invalid::Space).into())
    );
    let outputs = [BASIC, Output { port: 3, ..BASIC }];
    assert_eq!(
        c.submit(&s, generated(16, 16, &outputs)),
        Err(Invalid::Buffer(blit::Error::Overlap).into())
    );
    let outputs = [Output { width: 18, ..BASIC }];
    assert!(matches!(
        c.submit(&s, generated(16, 16, &outputs)),
        Err(Error::Invalid(Invalid::Buffer(_)))
    ));
    assert_eq!(c.pending(), None);
    assert_eq!(s.records().len(), before);
}
#[test]
fn wrong_version_and_aliasing() {
    let mut config = ModelConfig::default();
    config.queue.version ^= 1;
    let s = world_with(config);
    let mut c = Controller::new(s.mmio(), cfg(), allocate::<1>(&s, 128), None).unwrap();
    assert_eq!(
        s.run(c.start(&s)),
        Err(Unsupported::Version(r::VERSION ^ 1).into())
    );
    let area = || HostDma::new([0; 256], BusAddr(0x4000));
    assert!(matches!(
        Controller::new(s.mmio(), cfg(), [area()], Some((area(), 0))),
        Err(Error::Invalid(Invalid::Buffer(blit::Error::Overlap)))
    ));
    let outside = HostDma::new([0; 256], BusAddr(1 << 36));
    assert!(matches!(
        Controller::new(s.mmio(), cfg(), [outside], None),
        Err(Error::Invalid(Invalid::Buffer(blit::Error::Mapping)))
    ));
}
#[test]
fn dropped_size_and_missing_input_fail_before_success() {
    for (dma, missing) in [(false, false), (true, false), (true, true)] {
        let s = world();
        let mut c = host::<2>(&s, 512, dma);
        let mut request = job();
        if missing {
            request.input.source = exynos_mcsc::Source::Upstream;
        } else {
            s.with_device(|m, _| m.inject(Inject::Discard(r::POLY_SRC)));
        }
        let ticket = c.submit(&s, request).unwrap();
        let result = s.run(c.wait(&s));
        if missing {
            assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Frame,
                    ..
                })
            ));
        } else {
            assert!(matches!(result, Err(Error::Device(_))));
        }
        assert!(c.active(ticket));
        s.run(c.recover(&s)).unwrap();
        assert!(!c.active(ticket));
        s.run(c.stop(&s)).unwrap();
    }
}
