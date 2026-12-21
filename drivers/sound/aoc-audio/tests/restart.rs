//! Control publication, wrapping counters and service generations.
mod common;

use aoc_audio::{
    Capture, Data, Direction, Error, Fault, Invalid, Path, Pending, Playback, Service, Wait,
    command::output as o,
    detector::{Detector, Engine},
    voice::{Call, Leg, Session},
};
use aoc_audio_model::{Fault as Inject, Model, ModelConfig, Ring};
use common::{BUFFER, MIC, PCM, world};
use hw::{Kind, time::us};
use ipc_model::Boot;

#[test]
fn resume_after_timeout_or_cancellation_never_replays() {
    let (s, mut link, _, mut bytes) = world(Service::Output);
    for cancel in [true, false] {
        let mut q = Model::new(ModelConfig {
            latency: 14,
            ..ModelConfig::new(Service::Output)
        });
        let mut c = link.bind(&mut q, &mut bytes).unwrap();
        if cancel {
            assert!(s.run_within(us(1), c.dsp_mode(&s)).is_none());
        } else {
            assert!(matches!(
                s.run(c.dsp_mode(&s)),
                Err(Error::Timeout {
                    waiting_for: Wait::Reply,
                    ..
                })
            ));
        }
        let Some(Pending::Waiting(request)) = link.pending() else {
            panic!()
        };
        assert_eq!(request.id, o::DSP_MODE_GET.id);
        assert_eq!(link.outstanding(), 1);
        let mut c = link.bind(&mut q, &mut bytes).unwrap();
        if cancel {
            assert!(matches!(
                s.run(c.wait_reply(&s)),
                Err(Error::Timeout {
                    waiting_for: Wait::Reply,
                    ..
                })
            ));
            assert_eq!(c.pending(), Some(Pending::Waiting(request)));
        }
        let response = s.run(c.wait_reply(&s)).unwrap();
        assert!(response.header.matches(request));
        assert_eq!(response.payload, [0]);
        assert!(matches!(
            s.run(c.wait_reply(&s)),
            Err(Error::Invalid(Invalid::State))
        ));
        assert_eq!(q.history.len(), 1);
        assert_eq!(link.outstanding(), 0);
        assert_eq!(link.pending(), None);
    }
}

#[test]
fn publication_phase_survives_transport_loss() {
    let (s, mut link, mut q, mut bytes) = world(Service::Output);
    q.inject(Inject::Gone);
    let mut port = Boot::new(q, 0);
    let mut c = link.bind(&mut port, &mut bytes).unwrap();
    assert_eq!(s.run(c.dsp_mode(&s)), Err(Error::Gone));
    assert_eq!(c.try_message(), Err(Error::Gone));
    assert_eq!(s.run(c.dsp_mode(&s)), Err(Error::Gone));
    assert!(link.disconnected());
    let Some(Pending::Sending(req)) = link.pending() else {
        panic!()
    };
    assert_eq!(req.counter, 0);
    assert_eq!(req.id, o::DSP_MODE_GET.id);
    assert_eq!(link.generation(), Some(0));
    assert_eq!(link.outstanding(), 1);
    assert_eq!(port.port.history.len(), 0);
    for invalid in [None, Some(0)] {
        assert_eq!(
            link.after_reset(invalid),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(link.pending(), Some(Pending::Sending(req)));
    }
    port = Boot::new(Model::new(port.port.config()), 1);
    assert!(matches!(link.bind(&mut port, &mut bytes), Err(Error::Gone)));
    link.after_reset(Some(1)).unwrap();
    assert!(!link.disconnected());
    assert_eq!(link.outstanding(), 0);
    let mut c = link.bind(&mut port, &mut bytes).unwrap();
    assert_eq!(s.run(c.dsp_mode(&s)), Ok(0));
    assert_eq!(port.port.history[0].counter, 0);
    assert!(matches!(
        link.bind(&mut port.port, &mut bytes),
        Err(Error::Gone)
    ));
    assert!(link.disconnected());
    assert!(link.after_reset(Some(0)).is_err());
}

#[test]
fn retired_counters_cannot_alias_delayed_replies() {
    let (s, mut link, mut q, mut bytes) = world(Service::Output);
    q.inject(Inject::Missing);
    let mut c = link.bind(&mut q, &mut bytes).unwrap();
    assert!(matches!(s.run(c.dsp_mode(&s)), Err(Error::Timeout { .. })));
    for _ in 1..=u8::MAX {
        assert_eq!(s.run(c.dsp_mode(&s)), Ok(0));
    }
    // Inject::Stale emits the preceding counter, exactly the abandoned
    // value zero. Only the new counter one is allowed to satisfy this call.
    q.inject(Inject::Stale);
    let mut rejected = Vec::new();
    let mut sink = |p: &[u8]| rejected.push(p[1]);
    let mut c = link.listen(&mut q, &mut bytes, &mut sink).unwrap();
    assert_eq!(s.run(c.dsp_mode(&s)), Ok(0));
    assert_eq!(rejected, [0]);
    assert_eq!(q.history[256].counter, 1);
    assert_eq!(link.outstanding(), 1);
    assert_eq!(link.pending(), None);
    q.inject(Inject::Short(-8));
    let mut c = link.bind(&mut q, &mut bytes).unwrap();
    assert_eq!(
        s.run(c.dsp_mode(&s)),
        Err(Error::Device(Fault::Ambiguous(-8)))
    );
    assert!(matches!(link.pending(), Some(Pending::Waiting(_))));
    assert_eq!(link.outstanding(), 2);
}

#[test]
fn exhausted_namespace_and_late_drain() {
    let (s, mut link, mut q, mut bytes) = world(Service::Output);
    for index in 0..=u8::MAX {
        q.inject(Inject::Before);
        let mut c = link.bind(&mut q, &mut bytes).unwrap();
        assert_eq!(
            s.run(c.dsp_mode(&s)),
            Err(Error::Device(Fault::Transport(Kind::Device)))
        );
        assert_eq!(c.pending().unwrap().request().counter, index);
    }
    assert_eq!(link.outstanding(), 256);
    let mut c = link.bind(&mut q, &mut bytes).unwrap();
    assert_eq!(
        s.run(c.dsp_mode(&s)),
        Err(Error::Invalid(Invalid::Exhausted))
    );
    let mut reply = [0; 9];
    c.pending()
        .unwrap()
        .request()
        .encode(&mut reply, &[2])
        .unwrap();
    q.push(&reply);
    let mut c = link.bind(&mut q, &mut bytes).unwrap();
    assert_eq!(c.try_message().unwrap(), Some(reply.as_slice()));
    assert_eq!(c.pending(), None);
    assert_eq!(s.run(c.dsp_mode(&s)), Ok(0));
    assert_eq!(q.history[0].counter, 255);
    assert_eq!(link.outstanding(), 255);
    link.lost();
    link.after_reset(None).unwrap();
    assert_eq!((link.counter(), link.outstanding()), (0, 0));
}

#[test]
fn stale_input_stream_and_detector_cannot_stop_replacement() {
    let (s, mut link, q, mut bytes) = world(Service::Input);
    let mut old = Boot::new(q, 5);
    old.port.recognition.detectors[0].loaded = true;
    let mut c = link.bind(&mut old, &mut bytes).unwrap();
    let mut cap = Capture::new(MIC).unwrap();
    let mut detector = Detector::resident(Engine::Hotword);
    s.run(cap.prepare(&mut c, &s)).unwrap();
    s.run(cap.start(&mut c, &s, Path::Normal)).unwrap();
    s.run(detector.start(&mut c, &s)).unwrap();
    let mut stale = cap.data(32).unwrap();
    let mut fresh = Boot::new(Model::new(old.port.config()), 6);
    assert!(matches!(
        link.bind(&mut fresh, &mut bytes),
        Err(Error::Gone)
    ));
    link.after_reset(Some(6)).unwrap();
    fresh.port.recognition.detectors[0].loaded = true;
    let mut c = link.bind(&mut fresh, &mut bytes).unwrap();
    let mut next = Capture::new(MIC).unwrap();
    let mut active = Detector::resident(Engine::Hotword);
    s.run(next.prepare(&mut c, &s)).unwrap();
    s.run(next.start(&mut c, &s, Path::Normal)).unwrap();
    s.run(active.start(&mut c, &s)).unwrap();
    assert_eq!(s.run(cap.close(&mut c, &s)), Err(Error::Gone));
    assert_eq!(s.run(detector.close(&mut c, &s)), Err(Error::Gone));
    let mut input = Boot::new(Ring::new(32), 6);
    input.port.produce(b"test");
    assert_eq!(stale.reset(&mut input), Err(Error::Gone));
    assert_eq!(stale.discard(&mut input, &mut [0; 4]), Err(Error::Gone));
    assert_eq!(stale.read(&mut input, &mut [0; 4]), Err(Error::Gone));
    let mut out = [0; 4];
    assert_eq!(next.data(32).unwrap().read(&mut input, &mut out), Ok(4));
    assert_eq!(&out, b"test");
    s.run(active.close(&mut c, &s)).unwrap();
    s.run(next.close(&mut c, &s)).unwrap();
}

#[test]
fn legacy_voice_and_playback_require_fresh_handles_after_reset() {
    let (s, mut link, mut q, mut bytes) = world(Service::Output);
    let mut c = link.bind(&mut q, &mut bytes).unwrap();
    let mut p = Playback::new(PCM).unwrap();
    s.run(p.prepare(&mut c, &s)).unwrap();
    let mut session = Session::new(Call::Modem);
    s.run(session.acquire(&mut c, &s, Leg::Uplink)).unwrap();
    link.lost();
    let mut fresh = Model::new(q.config());
    link.after_reset(None).unwrap();
    let mut c = link.bind(&mut fresh, &mut bytes).unwrap();
    assert_eq!(
        s.run(session.acquire(&mut c, &s, Leg::Downlink)),
        Err(Error::Gone)
    );
    assert_eq!(
        s.run(session.release(&mut c, &s, Leg::Uplink)),
        Err(Error::Gone)
    );
    assert_eq!(s.run(session.close(&mut c, &s)), Err(Error::Gone));
    assert_eq!(s.run(p.volume(&mut c, &s, 1, 40)), Err(Error::Gone));
    assert_eq!(s.run(p.samples(&mut c, &s, true)), Err(Error::Gone));
    assert_eq!(s.run(p.close(&mut c, &s)), Err(Error::Gone));
    assert_eq!(fresh.history.len(), 0);
}

#[test]
fn copied_data_rejects_equal_cursors_after_replacement() {
    let mut data = Data::new(Direction::Playback, BUFFER, 4, 32).unwrap();
    let mut port = Boot::new(Ring::new(32), 0);
    data.reset(&mut port).unwrap();
    for replacement in [None, Some(1)] {
        port.generation = replacement;
        assert_eq!(data.write(&mut port, b"hold"), Err(Error::Gone));
        assert_eq!(data.progress(&mut port), Err(Error::Gone));
        assert_eq!(data.transferred(), 0);
    }
    port.generation = Some(0);
    assert_eq!(data.write(&mut port, b"send"), Ok(4));
}
