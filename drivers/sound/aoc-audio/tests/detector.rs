//! On-device recognition, unsolicited traffic and output monitor tests.
mod common;
use aoc_audio::{
    Error, Fault, Invalid, Sample, Service,
    command::{input as i, output as o},
    detector::{Bluetooth, Detector, Engine, Gain, Phase, Source, Switch},
    event::{Available, Component, Detection, Event, Level, Levels, MAX_LEVELS},
};
use aoc_audio_model::Fault as Inject;
use aoc_command::Header;
use binary32::Binary32;
use common::world;
use hw::time::us;
use proptest::prelude::*;

const SOURCE: Component = Component {
    block: 15,
    component: 8,
};

#[test]
fn detector_lifetime() {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    for engine in [
        Engine::Hotword,
        Engine::Music,
        Engine::MusicBreak,
        Engine::Media,
    ] {
        let mut d = Detector::new(engine);
        assert_eq!(d.engine(), engine);
        assert_eq!(d.phase(), Phase::Empty);
        assert!(q.detected(engine, 0, &[0; 32]).is_err());
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        assert!(s.run(d.start(&mut c, &s)).is_err());
        for offset in [0, 0x0123_4567] {
            s.run(d.write(&mut c, &s, offset)).unwrap();
        }
        assert_eq!(d.phase(), Phase::Writing);
        s.run(d.load(&mut c, &s)).unwrap();
        assert_eq!(d.phase(), Phase::Loaded);
        assert!(s.run(d.write(&mut c, &s, 3)).is_err());
        s.run(d.start(&mut c, &s)).unwrap();
        assert_eq!(d.phase(), Phase::Running);
        assert!(s.run(d.unload(&mut c, &s)).is_err());
        let state = &q.recognition.detectors[engine as usize];
        assert!(state.running && state.loaded);
        assert_eq!(state.offsets, [0, 0x0123_4567]);
        q.detected(engine, 255, &[9; 32]).unwrap();
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        assert_eq!(
            c.event().unwrap(),
            Some(Event::Detection(Detection {
                engine,
                payload: [9; 32]
            }))
        );
        assert_eq!(c.event().unwrap(), None);
        s.run(d.close(&mut c, &s)).unwrap();
        assert_eq!(d.phase(), Phase::Empty);
        let state = &q.recognition.detectors[engine as usize];
        assert!(!state.running && !state.loaded && state.offsets.is_empty());
    }
}
#[test]
fn borrowed_models_survive_close_and_overlapping_traffic() {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    q.recognition.detectors[0].loaded = true;
    q.recognition.early = Some([9; 32]);
    let mut d = Detector::resident(Engine::Hotword);
    let mut sink = Vec::new();
    let mut collect = |bytes: &[u8]| sink.push(bytes.to_vec());
    let mut c = link.listen(&mut q, &mut buf, &mut collect).unwrap();
    assert!(s.run(d.unload(&mut c, &s)).is_err());
    s.run(d.start(&mut c, &s)).unwrap();
    s.run(d.close(&mut c, &s)).unwrap();
    assert_eq!(d.phase(), Phase::Loaded);
    assert_eq!(sink.len(), 1);
    let event = Event::parse(Service::Input, &sink[0]).unwrap();
    assert_eq!(
        event,
        Event::Detection(Detection {
            engine: Engine::Hotword,
            payload: [9; 32]
        })
    );
    assert!(q.recognition.detectors[0].loaded);
    assert!(!q.recognition.detectors[0].running);
    assert_eq!(q.history.len(), 2);
}
#[test]
fn rejected_and_lost_model_commands() {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    let mut d = Detector::new(Engine::Hotword);
    q.inject_on(i::HOTWORD_LOAD_MODEL, Inject::Status(-3));
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(d.write(&mut c, &s, 32)).unwrap();
    assert_eq!(
        s.run(d.load(&mut c, &s)),
        Err(Error::Device(Fault::Status(-3)))
    );
    assert_eq!(d.phase(), Phase::Writing);
    s.run(d.load(&mut c, &s)).unwrap();
    q.inject(Inject::Missing);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    assert!(matches!(
        s.run(d.start(&mut c, &s)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(d.phase(), Phase::Failed);
    assert!(s.run(d.start(&mut c, &s)).is_err());
    assert!(s.run(d.close(&mut c, &s)).is_err());
    assert!(q.recognition.detectors[0].running);
    let mut d = Detector::resident(Engine::Music);
    q.recognition.detectors[1].loaded = true;
    q.inject(Inject::Missing);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    assert!(s.run_within(us(1), d.start(&mut c, &s)).is_none());
    assert_eq!(d.phase(), Phase::Pending);
    assert!(s.run(d.start(&mut c, &s)).is_err());
}

#[test]
fn hotword_preprocessing() {
    let (s, mut link, mut q, _) = world(Service::Input);
    let mut bytes = [0; 96];
    q.recognition.ticks = 0x1040_2345_1123_4567;
    q.identity = [42; 64];
    let mut c = link.bind(&mut q, &mut bytes).unwrap();
    let id = s.run(c.identity(&s)).unwrap();
    assert_eq!((id.version, id.payload), (1, [42; 64]));
    let source = s.run(c.hotword_source(&s)).unwrap();
    assert_eq!(source.input_hz, 48_000);
    assert_eq!(source.output.sample, Sample::I16);
    assert_eq!(source.output.rate_hz, 16_000);
    assert_eq!(source.pdm_mask, 3);
    assert_eq!(s.run(c.hotword_timestamp(&s)), Ok(0x1040_2345_1123_4567));
    for switch in [Switch::Aec, Switch::NeuralAec, Switch::Swap, Switch::Tap] {
        s.run(c.hotword(&s, switch, true)).unwrap();
    }
    for (v, g) in [
        (-105, Gain::EraserPre),
        (-202, Gain::EraserPost),
        (18, Gain::CleanerPost),
        (0, Gain::Bypass),
    ] {
        s.run(c.set_hotword_gain(&s, g, v)).unwrap();
        assert_eq!(s.run(c.hotword_gain(&s, g)), Ok(v));
    }
    for target in [Bluetooth::Modem, Bluetooth::Ap, Bluetooth::Hotword] {
        s.run(c.bluetooth_input(&s, target, true)).unwrap();
    }
    assert_eq!(
        s.run(c.hotword_offload(&s, Some(0))),
        Err(Error::Invalid(Invalid::Microphones))
    );
    s.run(c.hotword_offload(&s, Some(4))).unwrap();
    assert_eq!(q.recognition.switches, [true; 4]);
    assert_eq!(q.recognition.bluetooth, 7);
    assert_eq!(q.recognition.offload, 4);
    q.recognition.rates[0] = 8;
    let mut c = link.bind(&mut q, &mut bytes).unwrap();
    assert_eq!(
        s.run(c.hotword_source(&s)),
        Err(Error::Device(Fault::Format))
    );
    s.run(c.hotword_offload(&s, None)).unwrap();
    assert_eq!(q.recognition.offload, 0);
}
#[test]
fn notifications_are_service_local() {
    let mut msg = [0; 48];
    msg[..12].copy_from_slice(&[1, 7, 48, 0, 11, 0, 0, 0, 4, 3, 2, 1]);
    msg[12..].fill(57);
    assert_eq!(
        Event::parse(Service::Input, &msg),
        Ok(Event::Available(Available {
            tag: 0x0102_0304,
            payload: [57; 36]
        }))
    );
    assert_eq!(Event::parse(Service::Output, &msg), Ok(Event::Other(&msg)));
    for n in 0..msg.len() {
        assert!(Event::parse(Service::Input, &msg[..n]).is_err());
    }
    let mut response = [0; 40];
    Header::command(3, i::HOTWORD_DETECTED.id, 32)
        .unwrap()
        .encode(&mut response, &[5; 32])
        .unwrap();
    assert_eq!(
        Event::parse(Service::Output, &response),
        Ok(Event::Other(&response))
    );
    response[2] = 39;
    assert_eq!(
        Event::parse(Service::Input, &response[..39]),
        Err(Error::Device(Fault::Length))
    );
    response[2] = 40;
    response[6..8].copy_from_slice(&(-5_i16).to_le_bytes());
    assert_eq!(
        Event::parse(Service::Input, &response),
        Err(Error::Device(Fault::Status(-5)))
    );
}
#[test]
fn exposure_history_and_triggers() {
    let (s, mut link, mut q, mut small) = world(Service::Output);
    let mut c = link.bind(&mut q, &mut small).unwrap();
    assert!(matches!(
        s.run(c.levels(&s, SOURCE)),
        Err(Error::Invalid(Invalid::Workspace))
    ));
    let level = Binary32::from_scaled(81_250, 1000).unwrap();
    s.run(c.monitor(&s, true)).unwrap();
    assert!(
        s.run(c.set_rs2(&s, Binary32::from_bits(0x7fc0_0123)))
            .is_err()
    );
    s.run(c.set_rs2(&s, level)).unwrap();
    assert_eq!(s.run(c.rs2(&s)), Ok(level));
    q.timestamp = 0x0908_0706_0504_0302;
    q.levels = vec![level.to_bits(); MAX_LEVELS];
    q.level([15, 8], level.to_bits()).unwrap();
    let expected = Level {
        timestamp: q.timestamp,
        value: level,
        source: SOURCE,
    };
    let mut large = [0xaa; 502];
    let mut c = link.bind(&mut q, &mut large).unwrap();
    assert_eq!(c.event(), Ok(Some(Event::Level(expected))));
    let history = s.run(c.levels(&s, SOURCE)).unwrap();
    assert_eq!(
        (history.source, history.timestamp),
        (SOURCE, expected.timestamp)
    );
    assert_eq!(history.values().len(), MAX_LEVELS);
    assert!(history.values().all(|v| v == level));
    let last = q.history.last().unwrap();
    assert_eq!(last.cmd, o::MEL_GET_VALUE);
    assert_eq!(last.body[..492], [0; 492]);
    assert_eq!(last.body[492..], [15, 8]);
    q.levels.push(0);
    let mut c = link.bind(&mut q, &mut large).unwrap();
    assert!(matches!(
        s.run(c.levels(&s, SOURCE)),
        Err(Error::Device(Fault::Length))
    ));
    q.levels = vec![0x7f80_0000];
    let mut c = link.bind(&mut q, &mut large).unwrap();
    assert!(matches!(
        s.run(c.levels(&s, SOURCE)),
        Err(Error::Device(Fault::Format))
    ));
    s.run(c.monitor(&s, false)).unwrap();
    assert!(!q.monitoring);
}

proptest! {
    #[test]
    fn source_selectors(a in 0_u8..10,b in 0_u8..10,width in 0_u8..6,ch in 0_u8..8,path in any::<u8>()){
        let result=Source::decode([a,b],width,[ch,7],path);
        prop_assert_eq!(result.is_ok(),a<8&&b<8&&width<4&&(1..=6).contains(&ch));
        if let Ok(value)=result{
            prop_assert_eq!(value.output.channels,ch);
            prop_assert_eq!(value.path,path);
        }
    }
    #[test]
    fn malformed_events(data in prop::collection::vec(any::<u8>(),0..513)){
        let _=Event::parse(Service::Input,&data);
        let _=Event::parse(Service::Output,&data);
        let _=Levels::parse(&data);
    }
}
