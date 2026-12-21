//! Exercise GS CSIS_CORE capture and replay as one DMA ownership group.
mod common;
use common::{BANKS, FINISH, FIRST, IMAGE, LAST, Storage, bring_up, channel, launch_first, world};
use google_lwis::{
    Buffer, Check, Direction, Entry, Error, Fault, Invalid, Register, Response, Snapshot,
    State as Bus, Wait,
    zuma::capture::{
        Channel, Completion, Port, State,
        status::{Abort, Process, ReadError, WriteError},
    },
};
use google_lwis_model::capture::{Edge, Fault as Injection, abort, format, launch, pointer};
use hw::time::us;

#[test]
fn grouped_dma_and_frame_retirement() {
    let s = world();
    let ports = [
        FIRST,
        Port::phase(6).unwrap(),
        Port::virtual_channel(13).unwrap(),
        LAST,
    ];
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage, ports);
    let mask = ports.iter().fold(0, |m, p| m | p.bit());
    let mut scratch = [Snapshot::EMPTY; BANKS];
    let data = core::array::from_fn::<_, 128, _>(|i| i as u8);
    c.input(&s, LAST, 0, &data).unwrap();
    let mut cmd = [Entry::Ignore; 9];
    cmd[c.prefix()] = launch(mask);
    c.submit(&s, &mut cmd).unwrap();
    assert!(c.pending());
    assert!(c.stop(&s).is_err());
    assert!(c.input(&s, LAST, 0, &data).is_err());
    let hard = c.irq_handle().unwrap();
    let small = hard.take_irq(&mut scratch[..16]);
    assert_eq!(c.on_irq(&s, small), Err(Error::Invalid(Invalid::Storage)));
    assert!(s.irq_asserted());
    assert_eq!(c.on_irq(&s, hard.take_irq(&mut scratch)), Ok(None));
    assert!(!s.irq_asserted());
    s.advance(us(10));
    assert_eq!(c.on_irq(&s, hard.take_irq(&mut scratch)), Ok(None));
    assert_eq!(c.waiting(), mask);
    for p in ports {
        let status = c.channel(p).unwrap().status();
        assert!(
            status
                .events
                .process
                .contains(Process::DMA_DONE | Process::SHADOW)
        );
        assert!(!status.events.process.contains(Process::FRAME_DONE));
        assert_eq!(status.overflow.process.contains(Process::EOL), !p.reads());
    }
    s.advance(us(10));
    let done = c.on_irq(&s, hard.take_irq(&mut scratch)).unwrap().unwrap();
    let Completion::Frame(f) = done else { panic!() };
    assert_eq!(c.completed(), Some(f));
    assert_eq!(c.waiting(), 0);
    assert!(!c.pending());
    for p in &ports[..3] {
        let mut out = [0; 128];
        c.read(&s, f, *p, 0, &mut out).unwrap();
        for row in out.as_chunks::<32>().0 {
            assert_eq!(&row[..24], &[p.index() + 1; 24]);
            assert_eq!(&row[24..], &[0; 8]);
        }
    }
    assert!(c.read(&s, f, LAST, 0, &mut [0; 1]).is_err());
    assert!(c.read(&s, f, FIRST, 127, &mut [0; 2]).is_err());
    s.with_device(|d, _| {
        let replay = data
            .as_chunks::<32>()
            .0
            .iter()
            .flat_map(|r| r[..24].iter().copied())
            .collect::<Vec<_>>();
        assert_eq!(d.payload(LAST), replay);
    });
    let mut next = channel(&s, FIRST);
    c.exchange(&mut next).unwrap();
    assert_eq!(
        c.read(&s, f, FIRST, 0, &mut [0; 4]),
        Err(Error::Invalid(Invalid::Lease))
    );
    let mut first = [0; 4];
    next.into_buffers().read(&s, 64, &mut first).unwrap();
    assert_eq!(first, [1; 4]);
    c.submit(&s, &mut cmd).unwrap();
    let second = s.run(c.finish(&s, &mut scratch, FINISH)).unwrap();
    assert_ne!(second, done);
    c.stop(&s).unwrap();
    assert!(!s.irq_asserted());
}

#[test]
fn abort_times_out_without_releasing_a_mapping() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage, [FIRST]);
    let mut scratch = [Snapshot::EMPTY; BANKS];
    s.with_device(|d, _| d.inject(Injection::StallFrame));
    c.submit(&s, &mut launch_first()).unwrap();
    assert!(matches!(
        s.run(c.finish(&s, &mut scratch, FINISH)),
        Err(Error::Timeout {
            waiting_for: Wait::Capture,
            ..
        })
    ));
    assert_eq!(c.state(), State::Active);
    assert!(c.pending());
    s.with_device(|d, _| d.inject(Injection::StallAbort));
    c.abort(&s, &[abort(FIRST.bit())]).unwrap();
    assert!(s.run(c.finish(&s, &mut scratch, FINISH)).is_err());
    assert_eq!(c.state(), State::Aborting);
    assert!(c.pending());
    let events = c.channel(FIRST).unwrap().status().events;
    assert_eq!(events.abort, Abort::START | Abort::DMA_DONE);
    assert!(c.exchange(&mut channel(&s, FIRST)).is_err());
    s.with_device(|d, _| d.reset());
    c.after_reset(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert!(!c.pending());
    c.start(&s).unwrap();
    assert_eq!(c.completed(), None);
    c.stop(&s).unwrap();
}

#[test]
fn old_irq_cannot_complete_an_abort() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage, [FIRST]);
    let mut scratch = [Snapshot::EMPTY; BANKS];
    c.submit(&s, &mut launch_first()).unwrap();
    s.advance(us(20));
    let previous = c.irq_handle().unwrap().take_irq(&mut scratch);
    c.abort(&s, &[abort(FIRST.bit())]).unwrap();
    assert_eq!(c.on_irq(&s, previous), Err(Error::Invalid(Invalid::Lease)));
    assert!(c.pending());
    assert_eq!(
        s.run(c.finish(&s, &mut scratch, FINISH)),
        Ok(Completion::Aborted)
    );
    assert!(!c.pending());
    assert_eq!(c.completed(), None);
    c.stop(&s).unwrap();
}

#[test]
fn shared_exhaustion_wins_over_done() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage, [FIRST]);
    let mut scratch = [Snapshot::EMPTY; BANKS];
    for split in [true, false] {
        c.submit(&s, &mut launch_first()).unwrap();
        s.advance(us(20));
        s.with_device(|d, _| d.inject(Injection::Full));
        let result = if split {
            c.on_irq(&s, c.irq_handle().unwrap().take_irq(&mut scratch))
        } else {
            c.poll(&s, &mut scratch)
        };
        assert_eq!(
            result,
            Err(Error::Device(Fault::Capture {
                channels: 0,
                full: true
            }))
        );
        assert_eq!(c.state(), State::Failed);
        assert!(c.pending() && c.full());
        assert!(c.channel(FIRST).unwrap().status().complete());
        c.abort(&s, &[abort(FIRST.bit())]).unwrap();
        assert_eq!(
            s.run(c.finish(&s, &mut scratch, FINISH)),
            Ok(Completion::Aborted)
        );
    }
    c.stop(&s).unwrap();
}

#[test]
fn diagnostics_and_repeated_terminal_event() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage, [FIRST, LAST]);
    let mut scratch = [Snapshot::EMPTY; BANKS];
    let mask = FIRST.bit() | LAST.bit();
    let mut cmd = [Entry::Ignore; 5];
    cmd[4] = launch(mask);
    c.submit(&s, &mut cmd).unwrap();
    s.with_device(|d, _| {
        d.inject(Injection::Edge(FIRST, Edge::Error(0x38)));
        d.inject(Injection::Edge(LAST, Edge::Error(3)));
    });
    assert_eq!(
        c.poll(&s, &mut scratch),
        Err(Error::Device(Fault::Capture {
            channels: mask,
            full: false
        }))
    );
    let image = c.channel(FIRST).unwrap().status().events;
    let reader = c.channel(LAST).unwrap().status().events;
    assert_eq!(
        image.write,
        WriteError::EBUF | WriteError::LATE | WriteError::WDMA
    );
    assert_eq!(reader.read, ReadError::RDMA | ReadError::SBWC);
    c.abort(&s, &[abort(mask)]).unwrap();
    assert_eq!(
        s.run(c.finish(&s, &mut scratch, FINISH)),
        Ok(Completion::Aborted)
    );
    c.submit(&s, &mut cmd).unwrap();
    s.advance(us(20));
    s.with_device(|d, _| d.inject(Injection::Edge(FIRST, Edge::Process(0x10))));
    assert!(c.poll(&s, &mut scratch).is_err());
    assert!(c.pending());
    assert_eq!(
        c.channel(FIRST).unwrap().status().overflow.process,
        Process::DMA_DONE | Process::EOL
    );
    c.abort(&s, &[abort(mask)]).unwrap();
    s.advance(us(20));
    s.with_device(|d, _| d.inject(Injection::Edge(LAST, Edge::Abort(1))));
    assert!(c.poll(&s, &mut scratch).is_err());
    assert!(c.pending());
    s.with_device(|d, _| d.reset());
    c.after_reset(&s).unwrap();
}

#[test]
fn rejected_program_and_partial_publication() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage, [FIRST]);
    let mut scratch = [Snapshot::EMPTY; BANKS];
    let mark = s.records().len();
    for bad in [
        Entry::Ignore,
        Entry::Write(pointer(FIRST).low, 0),
        Entry::Write(Register::dword(0, 0x410), 0),
        Entry::Wait(us(1)),
    ] {
        assert!(
            c.submit(&s, &mut [Entry::Ignore, Entry::Ignore, bad])
                .is_err()
        );
    }
    assert_eq!(s.records().len(), mark);
    assert!(!c.pending());
    let mut armed = [
        Entry::Ignore,
        Entry::Ignore,
        launch(1),
        Entry::Assert(Check::new(Register::dword(0, 0x94), 1, 0)),
    ];
    assert!(matches!(
        c.submit(&s, &mut armed),
        Err(Error::Device(Fault::Assertion { entry: 3, .. }))
    ));
    assert!(c.pending());
    assert_eq!(c.state(), State::Failed);
    assert!(c.abort(&s, &[Entry::Ignore]).is_err());
    c.abort(&s, &[abort(FIRST.bit())]).unwrap();
    assert_eq!(
        s.run(c.finish(&s, &mut scratch, FINISH)),
        Ok(Completion::Aborted)
    );
    c.stop(&s).unwrap();
}

#[test]
fn asymmetric_or_missing_buffers() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage, [FIRST]);
    let mut scratch = [Snapshot::EMPTY; BANKS];
    let buffer = |dir| Buffer::new(s.alloc(256, 64), dir).unwrap();
    let invalid = Channel::new(FIRST, pointer(FIRST), buffer(Direction::ToDevice), IMAGE);
    assert!(matches!(invalid, Err(Error::Invalid(Invalid::Ownership))));
    let mut alias =
        Channel::new(FIRST, pointer(FIRST), buffer(Direction::FromDevice), IMAGE).unwrap();
    c.exchange(&mut alias).unwrap();
    c.submit(&s, &mut launch_first()).unwrap();
    assert!(s.run(c.finish(&s, &mut scratch, FINISH)).is_err());
    assert_eq!(
        c.channel(FIRST).unwrap().status().events.write,
        WriteError::WDMA
    );
    c.abort(&s, &[abort(FIRST.bit())]).unwrap();
    assert_eq!(
        s.run(c.finish(&s, &mut scratch, FINISH)),
        Ok(Completion::Aborted)
    );
    c.exchange(&mut alias).unwrap();
    s.run(c.configure(&s, &format(FIRST, 20, 32, 4), &mut Response::empty()))
        .unwrap();
    c.submit(&s, &mut launch_first()).unwrap();
    assert!(s.run(c.finish(&s, &mut scratch, FINISH)).is_err());
    assert_eq!(
        c.channel(FIRST).unwrap().status().events.write,
        WriteError::SIZE
    );
    c.abort(&s, &[abort(FIRST.bit())]).unwrap();
    assert_eq!(
        s.run(c.finish(&s, &mut scratch, FINISH)),
        Ok(Completion::Aborted)
    );
    c.stop(&s).unwrap();
}

#[test]
fn cancelled_setup_and_frame_wait() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage, [FIRST]);
    let mut scratch = [Snapshot::EMPTY; BANKS];
    let setup = [Entry::Ignore, Entry::Wait(us(60))];
    assert!(
        s.run_within(us(5), c.configure(&s, &setup, &mut Response::empty()))
            .is_none()
    );
    assert_eq!(c.bus_state(), Bus::Executing);
    assert!(c.submit(&s, &mut launch_first()).is_err());
    assert_eq!(c.cancel_setup(&s).unwrap().completed, 1);
    c.submit(&s, &mut launch_first()).unwrap();
    assert!(
        s.run_within(us(6), c.finish(&s, &mut scratch, FINISH))
            .is_none()
    );
    assert!(c.pending());
    assert!(matches!(
        s.run(c.finish(&s, &mut scratch, FINISH)),
        Ok(Completion::Frame(_))
    ));
    assert_eq!(c.completed().unwrap().serial(), 1);
    c.stop(&s).unwrap();
}

#[test]
fn mask_latch_and_disappearance() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = storage.attach(&s, s.mmio(), [FIRST]).unwrap();
    s.with_device(|d, _| d.inject(Injection::Stuck(0x410)));
    assert!(matches!(
        c.start(&s),
        Err(Error::Device(Fault::Mask { .. }))
    ));
    s.with_device(|d, _| d.reset());
    c.after_reset(&s).unwrap();
    c.start(&s).unwrap();
    let mut scratch = [Snapshot::EMPTY; BANKS];
    c.submit(&s, &mut launch_first()).unwrap();
    s.with_device(|d, _| d.vanish());
    assert_eq!(c.poll(&s, &mut scratch), Err(Error::Gone));
    assert!(c.pending());
    assert_eq!(c.after_reset(&s), Err(Error::Gone));
    assert!(!c.pending());
}

#[test]
fn rejected_dma_route_retains_both_channels_until_abort() {
    let s = world();
    let mut storage = Storage::new();
    let mut capture = bring_up(&s, &mut storage, [FIRST, LAST]);
    let extra = s.alloc(32, 32);
    s.with_device(|m, _| m.map(&extra));
    capture.input(&s, LAST, 0, &[0x6d; 128]).unwrap();
    s.with_bus(|bus| sim::DmaPages::new(4096).unwrap().install(bus));
    let mut command = [Entry::Ignore; 5];
    let mask = FIRST.bit() | LAST.bit();
    command[capture.prefix()] = launch(mask);
    let mut scratch = [Snapshot::EMPTY; BANKS];
    capture.submit(&s, &mut command).unwrap();
    assert!(!s.with_device(|m, _| m.unmap(&extra)));
    assert!(s.run(capture.finish(&s, &mut scratch, FINISH)).is_err());
    assert!(capture.pending());
    assert_eq!(
        capture.channel(FIRST).unwrap().status().events.write,
        WriteError::WDMA
    );
    assert_eq!(
        capture.channel(LAST).unwrap().status().events.read,
        ReadError::RDMA
    );
    assert!(capture.stop(&s).is_err());
    capture.abort(&s, &[abort(mask)]).unwrap();
    assert_eq!(
        s.run(capture.finish(&s, &mut scratch, FINISH)),
        Ok(Completion::Aborted)
    );
    capture.stop(&s).unwrap();
    assert!(s.with_device(|m, _| m.unmap(&extra)));
    for dma in capture.into_buffers() {
        assert!(s.with_device(|m, _| m.unmap(&dma)));
        assert!(!s.with_device(|m, _| m.unmap(&dma)));
    }
}
