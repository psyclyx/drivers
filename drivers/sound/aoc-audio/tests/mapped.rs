//! Synthetic cursor and command peer tests.
mod common;
use aoc_audio::{
    Capture, Error, Fault, Invalid, Mapped, Path, Playback, PlaybackConfig, Service, State,
    command::output as o,
    mapped::{Counters, Frames},
    wire::{Codec, Decoder, Mode},
};
use common::{BUFFER, MIC, PCM, world};
use hw::{BusAddr, Kind, Segment};
use ipc::{
    Cyclic,
    cyclic::{Flow, Snapshot},
};
use ipc_model::Mapped as Ring;
use proptest::prelude::*;

fn ring(flow: Flow) -> Ring {
    Ring::new(Snapshot {
        generation: 1,
        channel: 0,
        flow,
        buffer: Segment::new(BusAddr(4096), 37),
        cursor: 29,
        tx: u32::MAX - 8,
        rx: u32::MAX - 8,
    })
}
fn play() -> (Mapped, Ring) {
    let (s, mut link, mut q, mut buf) = world(Service::Output);
    let mut pb = Playback::new(PCM).unwrap();
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(pb.prepare(&mut c, &s)).unwrap();
    let io = ring(Flow::Output);
    (pb.mapped(&io).unwrap(), io)
}
fn record() -> (Mapped, Ring) {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    let mut cap = Capture::new(MIC).unwrap();
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(cap.prepare(&mut c, &s)).unwrap();
    let io = ring(Flow::Input);
    (cap.mapped(Path::Mmap, 2, BUFFER, &io).unwrap(), io)
}
fn decoder(codec: Codec) -> PlaybackConfig {
    let mut cfg = PCM;
    cfg.entry.mode = Mode::Offload;
    cfg.decoder = Some(Decoder {
        codec,
        options: [0x55; 14],
        gapless: false,
    });
    cfg
}

#[test]
fn pcm_periods_and_wrapped_position_use_distinct_geometries() {
    let (mut pb, mut io) = play();
    let first = pb.poll(&mut io).unwrap();
    assert_eq!(
        (first.offset(), first.bytes(), first.split()),
        (29, 37, (8, 29))
    );
    assert_eq!(first.progress().bytes, 0);
    assert_eq!(io.snapshot().unwrap().pending(), 37);
    io.advance(25).unwrap();
    let ready = pb.observe(&io).unwrap();
    assert_eq!(ready.progress().periods, 3);
    assert_eq!(ready.progress().frames, 6);
    assert_eq!(ready.progress().aligned, 24);
    assert_eq!(ready.progress().available, 25);
    assert_eq!(ready.split(), (8, 17));
    io.advance(10).unwrap();
    pb.complete(&mut io, ready).unwrap();
    assert!(pb.complete(&mut io, ready).is_err());
    let next = pb.poll(&mut io).unwrap();
    assert_eq!(next.progress().bytes, 35);
    assert_eq!(next.progress().position, 3);
    assert_eq!(next.progress().periods, 1);
    assert_eq!(next.bytes(), 10);
    assert_eq!(pb.poll(&mut io).unwrap().bytes(), 0);
}
#[test]
fn capture_does_not_commit_an_overwritten_generation() {
    let (mut cap, mut io) = record();
    io.advance(8).unwrap();
    let first = cap.observe(&io).unwrap();
    assert_eq!((first.offset(), first.split()), (29, (8, 0)));
    io.advance(30).unwrap();
    assert_eq!(
        cap.complete(&mut io, first),
        Err(Error::Device(Fault::Overrun(1)))
    );
    assert_eq!(cap.observed(), 0);
    let next = cap.poll(&mut io).unwrap();
    assert_eq!((next.offset(), next.bytes(), next.lost()), (30, 37, 1));
    assert_eq!(next.progress().periods, 4);
    assert_eq!(next.progress().available, 37);
    assert_eq!(io.snapshot().unwrap().pending(), 38);
    io.advance(9).unwrap();
    let late = cap.observe(&io).unwrap();
    io.advance(28).unwrap();
    cap.complete(&mut io, late).unwrap();
    let saved = cap.poll(&mut io).unwrap();
    assert_eq!((saved.bytes(), saved.lost()), (28, 0));
    assert_eq!(saved.progress().bytes, 75);
}
#[test]
fn output_publication_and_snapshot_faults_retain_work() {
    let (mut pb, mut io) = play();
    let first = pb.observe(&io).unwrap();
    io.publish_error = Some(Kind::Gone);
    assert_eq!(pb.complete(&mut io, first), Err(Error::Gone));
    assert_eq!(pb.observe(&io).unwrap(), first);
    pb.complete(&mut io, first).unwrap();
    io.advance(20).unwrap();
    io.snapshot_error = Some(Kind::Timeout);
    assert_eq!(
        pb.observe(&io),
        Err(Error::Device(Fault::Transport(Kind::Timeout)))
    );
    io.snapshot_error = None;
    assert_eq!(pb.observed(), 0);
    assert_eq!(pb.poll(&mut io).unwrap().progress().bytes, 20);
    assert_eq!(pb.observed(), 20);
    let mut other = io.snapshot().unwrap();
    other.buffer.addr = BusAddr(0x8000);
    assert_eq!(
        pb.observe(&Ring::new(other)),
        Err(Error::Device(Fault::Counter))
    );
}
#[test]
fn peer_changes_local_counter_or_cursor() {
    let (mut pb, mut io) = play();
    let observed = pb.observe(&io).unwrap();
    io.publish(observed.snapshot(), 1).unwrap();
    assert!(pb.complete(&mut io, observed).is_err());
    assert!(pb.observe(&io).is_err());
    let (mut cap, mut input) = record();
    let mut stale = input.snapshot().unwrap();
    stale.cursor = 1;
    input = Ring::new(stale);
    assert!(cap.poll(&mut input).is_err());
}
#[test]
fn binding_checks_direction_size_and_preparation() {
    let (s, mut link, mut q, mut buf) = world(Service::Output);
    let mut pb = Playback::new(PCM).unwrap();
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    let io = ring(Flow::Output);
    assert!(pb.mapped(&io).is_err());
    s.run(pb.prepare(&mut c, &s)).unwrap();
    assert!(matches!(
        pb.mapped(&ring(Flow::Input)),
        Err(Error::Invalid(Invalid::Direction))
    ));
    let mut short = io.snapshot().unwrap();
    short.buffer.len = 31;
    assert!(matches!(
        pb.mapped(&Ring::new(short)),
        Err(Error::Invalid(Invalid::Buffer))
    ));
    let m = pb.mapped(&io).unwrap();
    assert_eq!(m.segment(), io.snapshot().unwrap().buffer);
    assert!(pb.mapped(&io).is_err());
    assert!(pb.data(37).is_err());
    s.run(pb.start(&mut c, &s)).unwrap();
    assert_eq!(pb.state(), State::Running);
    s.run(pb.close(&mut c, &s)).unwrap();
}
#[test]
fn capture_requires_known_origin_and_inactive_tap() {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    let mut cap = Capture::new(MIC).unwrap();
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    let mut io = ring(Flow::Input);
    assert!(cap.mapped(Path::Mmap, 2, BUFFER, &io).is_err());
    s.run(cap.prepare(&mut c, &s)).unwrap();
    io.advance(1).unwrap();
    assert!(matches!(
        cap.mapped(Path::Mmap, 2, BUFFER, &io),
        Err(Error::Device(Fault::Counter))
    ));
    let io = ring(Flow::Input);
    assert!(cap.mapped(Path::Mmap, 3, BUFFER, &io).is_err());
    s.run(cap.start(&mut c, &s, Path::Mmap)).unwrap();
    assert!(cap.mapped(Path::Mmap, 2, BUFFER, &io).is_err());
    assert!(cap.mapped(Path::Raw, 1, BUFFER, &io).is_ok());
    s.run(cap.close(&mut c, &s)).unwrap();
}
#[test]
fn decoder_prime_is_bounded_and_pcm_option_is_scoped() {
    for codec in [Codec::Pcm, Codec::Opus] {
        let (s, mut link, mut q, mut buf) = world(Service::Output);
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        let mut pb = Playback::new(decoder(codec)).unwrap();
        s.run(pb.prepare(&mut c, &s)).unwrap();
        let mut io = ring(Flow::Output);
        let mut track = pb.mapped(&io).unwrap();
        let prime = track.poll(&mut io).unwrap();
        assert_eq!((prime.bytes(), prime.progress().available), (32, 37));
        s.run(pb.start(&mut c, &s)).unwrap();
        io.advance(16).unwrap();
        let refill = track.poll(&mut io).unwrap();
        assert_eq!((refill.bytes(), refill.progress().frames), (21, 16));
        s.run(pb.stop(&mut c, &s)).unwrap();
        s.run(pb.prepare(&mut c, &s)).unwrap();
        assert!(pb.data(37).is_ok());
        s.run(pb.start(&mut c, &s)).unwrap();
        s.run(pb.close(&mut c, &s)).unwrap();
        let mut setup = q.history.iter().filter(|v| v.cmd == o::DECODER_CFG);
        let mut expected = [0x55; 14];
        if codec == Codec::Pcm {
            expected[2] = 1;
        }
        assert_eq!(&setup.next().unwrap().body[33..], &expected);
        assert_eq!(&setup.next().unwrap().body[33..], &[0x55; 14]);
    }
}
#[test]
fn measured_rendered_and_decoder_deltas() {
    let (s, mut link, mut q, mut buf) = world(Service::Output);
    let mut cfg = decoder(Codec::Opus);
    cfg.entry.format.rate_hz = 44_100;
    let mut pb = Playback::new(cfg).unwrap();
    q.frames = 19;
    q.samples = 113;
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(pb.prepare(&mut c, &s)).unwrap();
    s.run(pb.start(&mut c, &s)).unwrap();
    let start = s.run(pb.counters(&mut c, &s)).unwrap();
    q.samples += 48_000;
    q.frames += 44_224;
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    let end = s.run(pb.counters(&mut c, &s)).unwrap();
    assert_eq!(
        end.since(start),
        Ok(Frames {
            decoded: 44_224,
            rendered: 44_100
        })
    );
    assert!(start.since(end).is_err());
    assert!(end.since(Counters { source: 9, ..start }).is_err());
    assert!(
        end.since(Counters {
            rate_hz: 0,
            ..start
        })
        .is_err()
    );
}
#[test]
fn wide_scaling_never_wraps() {
    let base = Counters {
        decoded: 0,
        samples: 0,
        rate_hz: 48_000,
        source: 0,
    };
    let end = Counters {
        samples: u64::MAX,
        ..base
    };
    assert_eq!(end.since(base).unwrap().rendered, u64::MAX);
    let high = Counters {
        rate_hz: 192_000,
        ..base
    };
    assert_eq!(
        Counters {
            samples: u64::MAX,
            ..high
        }
        .since(high),
        Err(Error::Invalid(Invalid::Count))
    );
}

proptest! {
    #[test]
    fn capture_tracks_arbitrary_counter_wraps(steps in prop::collection::vec(any::<u32>(),1..24)){
        let (mut cap,mut io)=record();
        let mut total=0u64;
        for n in steps{
            io.advance(n).unwrap();
            let w=cap.poll(&mut io).unwrap();
            total+=u64::from(n);
            let retained=n.min(37);
            prop_assert_eq!(u64::from(w.offset()),(29+total-u64::from(retained))%37);
            prop_assert_eq!(w.lost(),n-retained);
            prop_assert_eq!(w.bytes(),retained);
            prop_assert_eq!(w.progress().bytes,total);
            prop_assert_eq!(u64::from(w.progress().position),total%32);
        }
    }
}
