//! Legacy and topology detection sessions, API gating and cleanup.
mod common;
use common::{LAB, OPEN, PARAM, Pool, S, SOUND, T, basic, cfg, host, model, ops, session, sink};
use q6::{
    Id, Layout,
    lsm::{Media, Mode, Open, Property, Record, Status, id, opcode as op},
};
use q6listen::{
    Command, Completion, Controller, Error, Event, Fault, Input, Invalid, Lab, Model, Module,
    Session, State, Step,
};
use q6listen_model::{Fault as Inject, Port};
#[test]
fn legacy_wakeup_uses_short_headers_and_raw_registration() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut config = cfg();
    config.layout = Layout::Legacy;
    config.api = 1;
    let mut c = pool.start(&s, config);
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        client
            .execute(&s, S, Command::Open(Open::Wakeup))
            .await
            .unwrap();
        client.connect(&s, S, Input::port(0x1001)).await.unwrap();
        client
            .wakeup(&s, S, Mode::Verification, true, &[46, 58])
            .await
            .unwrap();
        client
            .load(&s, S, SOUND, Model::Wakeup, &[4; 317])
            .await
            .unwrap();
        client.execute(&s, S, Command::Start).await.unwrap();
        s.with_device(|m, _| {
            let remote = m.session(S);
            assert!(remote.active && remote.legacy);
            assert_eq!(remote.model(), Some(&[4; 317][..]));
            assert_eq!(
                remote.parameter(Id::new(id::WAKEUP, id::MODE)).unwrap(),
                [1, 0, 0, 0, 7, 0, 0, 0]
            );
            assert_eq!(
                remote
                    .parameter(Id::new(id::WAKEUP, id::CONFIDENCE))
                    .unwrap(),
                [2, 46, 58, 0]
            );
        });
        client.shutdown(&s, S).await.unwrap();
    });
    assert_eq!(
        ops(&s),
        [
            op::OPEN,
            op::SET,
            op::SET,
            op::SET,
            op::MAP,
            op::REGISTER,
            op::START,
            op::STOP,
            op::DEREGISTER,
            op::UNMAP,
            op::CLOSE
        ]
    );
    c.stop(&s).unwrap();
    assert!(s.with_device(|m, _| m.session(S).clean()));
}
#[test]
fn factory_session_limits_and_versions() {
    let s = host();
    let mut scratch = [0; 128];
    let mut cfg = cfg();
    cfg.api = 2;
    let mut c = Controller::control_only(cfg, &mut scratch).unwrap();
    let mut port = Port(&s);
    assert_eq!(
        c.bind(&mut port, sink).validate(S, OPEN),
        Err(Error::Invalid(Invalid::State))
    );
    c.start(&s).unwrap();
    assert!(c.start(&s).is_err());
    s.run(async {
        let mut client = c.bind(&mut port, sink);
        assert_eq!(
            client.execute(&s, S, OPEN).await,
            Err(Error::Invalid(Invalid::Version))
        );
        for i in 1..=Session::COUNT {
            let sid = session(i);
            client
                .execute(&s, sid, Command::Open(Open::Topology(u32::from(i))))
                .await
                .unwrap();
            assert_eq!(client.controller().stream(sid).stages, 1);
            assert!(client.validate(sid, Command::Open(Open::Wakeup)).is_err());
        }
    });
    assert!(c.stop(&s).is_err());
    for i in 1..=Session::COUNT {
        s.run(c.bind(&mut port, sink).shutdown(&s, session(i)))
            .unwrap();
    }
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    c.start(&s).unwrap();
    c.stop(&s).unwrap();
}
#[test]
fn graph_input_controls_and_get_callback() {
    let s = host();
    let mut scratch = [0; 128];
    let mut c = basic(&s, &mut scratch);
    let mut data = Vec::new();
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, |event| {
            if let Event::Parameter(sid, p) = event {
                assert_eq!(sid, S);
                assert_eq!(p.id, PARAM);
                data.extend_from_slice(p.data);
            }
        });
        client.execute(&s, S, OPEN).await.unwrap();
        let media = Media::standard(48_000, 24, 9).unwrap();
        let mut input = Input {
            port: 0x1001,
            unprocessed: true,
            media: Some(media),
            variable: false,
        };
        assert!(client.connect(&s, S, input).await.is_err());
        assert_eq!(ops(&s), [op::OPEN_V3]);
        input.variable = true;
        client.connect(&s, S, input).await.unwrap();
        let stream = client.controller().stream(S);
        assert_eq!(stream.stages, 2);
        assert!(!stream.legacy);
        client
            .execute(
                &s,
                S,
                Command::Set(Record {
                    id: PARAM,
                    property: Property::EventType(true, 7),
                }),
            )
            .await
            .unwrap();
        assert_eq!(
            client.execute(&s, S, Command::Get(PARAM, 32)).await,
            Ok(Completion::Parameter(12))
        );
        let before = ops(&s);
        assert!(client.validate(S, Command::Get(PARAM, 100)).is_err());
        assert_eq!(before, ops(&s));
        assert_eq!(
            client.execute(&s, S, Command::Get(Id::new(1, 2), 4)).await,
            Err(Error::Device(Fault::Status(apr::status::HANDLE)))
        );
        s.with_device(|m, _| {
            let remote = m.session(S);
            assert_eq!(
                remote
                    .parameter(Id::new(id::FRAMEWORK, id::MEDIA_V2))
                    .unwrap()
                    .len(),
                24
            );
            assert_eq!(
                remote.parameter(Id::new(id::FRAMEWORK, id::PORT)).unwrap(),
                [1, 0, 0, 0, 1, 16, 1, 0]
            );
        });
        client.shutdown(&s, S).await.unwrap();
    });
    assert_eq!(data, [1, 0, 0, 0, 1, 0, 0, 0, 7, 0, 0, 0]);
}
#[test]
fn detect_on_another_session_during_command_wait() {
    let s = host();
    let mut scratch = [0; 128];
    let mut c = basic(&s, &mut scratch);
    let mut events = Vec::new();
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, |event| match event {
            Event::Detection(sid, d) => events.push((sid, d.timestamp, d.status, d.data.to_vec())),
            Event::Status(sid, bytes) => events.push((sid, None, Status::Running, bytes.to_vec())),
            _ => panic!(),
        });
        client.execute(&s, S, OPEN).await.unwrap();
        client.execute(&s, S, Command::Start).await.unwrap();
        s.with_device(|m, _| {
            m.detect(S, 90, &[42]);
            m.event(S, op::STATUS, &[1]);
            m.event(T, op::DETECTION, &[]);
        });
        client.execute(&s, T, OPEN).await.unwrap();
        assert!(!client.controller().stream(S).buffering);
        assert!(client.controller().stream(S).active);
        client.shutdown(&s, T).await.unwrap();
        client.shutdown(&s, S).await.unwrap();
    });
    assert_eq!(
        events,
        [
            (S, Some(90), Status::Detected, vec![42]),
            (S, None, Status::Running, vec![1])
        ]
    );
}
#[test]
fn lab_failure_disables_only_the_target_stage() {
    let s = host();
    let mut scratch = [0; 128];
    let mut c = basic(&s, &mut scratch);
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        client.execute(&s, S, OPEN).await.unwrap();
        client.lookahead(&s, S, Lab::LINUX).await.unwrap();
        let second = Module {
            id: id::LAB,
            instance: 1,
        };
        let lab = Lab {
            stage: 1,
            module: second,
            channels: &[255, 0],
            ..Lab::LINUX
        };
        for skip in [1, 2] {
            s.with_device(|m, _| m.link.inject_after(op::SET_V3, skip, Inject::Reject(37)));
            assert_eq!(
                client.lookahead(&s, S, lab).await,
                Err(Error::Device(Fault::Status(37)))
            );
            assert_eq!(client.controller().stream(S).lab, [Some(Module::LAB), None]);
        }
        client.lookahead(&s, S, lab).await.unwrap();
        assert!(
            client
                .validate(S, Command::Lab(1, Module::LAB, false))
                .is_err()
        );
        client.shutdown(&s, S).await.unwrap();
    });
    assert!(s.with_device(|m, _| m.session(S).clean()));
}
#[test]
fn local_preflight_errors_never_publish() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.open(&s);
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        assert!(
            client
                .lookahead(
                    &s,
                    S,
                    Lab {
                        channels: &[99],
                        ..Lab::LINUX
                    }
                )
                .await
                .is_err()
        );
        assert!(
            client
                .lookahead(
                    &s,
                    S,
                    Lab {
                        stage: 2,
                        ..Lab::LINUX
                    }
                )
                .await
                .is_err()
        );
        assert!(
            client
                .wakeup(&s, S, Mode::Keyword, true, &[1])
                .await
                .is_err()
        );
        assert!(
            client
                .connect(
                    &s,
                    S,
                    Input {
                        unprocessed: true,
                        ..Input::port(id::ADM_PORT)
                    }
                )
                .await
                .is_err()
        );
        assert!(client.load(&s, S, LAB, model(0, 0), &[1]).await.is_err());
        assert!(
            client
                .load(&s, S, SOUND, Model::Wakeup, &[1])
                .await
                .is_err()
        );
        for cmd in [
            Command::Deregister(0),
            Command::Register(SOUND),
            Command::Stop,
            Command::EndBuffer,
            Command::Set(Module::LAB.record(id::LAB_ENABLE, Property::LabEnable(true))),
            Command::Packed(&[0]),
        ] {
            assert!(client.validate(S, cmd).is_err());
        }
        assert_eq!(ops(&s), [op::OPEN_V3]);
        assert_eq!(client.step(&s), Ok(Step::Empty));
        client.shutdown(&s, S).await.unwrap();
    });
}
#[test]
fn start_event_before_ack_and_shutdown_retry() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.open(&s);
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        client.lookahead(&s, S, Lab::LINUX).await.unwrap();
        s.with_device(|m, _| m.link.inject(op::START, Inject::Hold));
        assert!(client.try_submit(&s, S, Command::Start).unwrap());
        s.with_device(|m, _| {
            m.detect(S, 100, &[]);
            m.link.release(0);
        });
        assert_eq!(client.step(&s), Ok(Step::Event));
        assert!(client.controller().stream(S).buffering);
        client.finish(&s).await.unwrap();
        assert!(client.validate(S, Command::Stop).is_err());
        s.with_device(|m, _| m.link.inject(op::STOP, Inject::Reject(5)));
        assert_eq!(
            client.shutdown(&s, S).await,
            Err(Error::Device(Fault::Status(5)))
        );
        assert!(!client.controller().stream(S).buffering);
        client.shutdown(&s, S).await.unwrap();
    });
    assert_eq!(
        ops(&s).iter().filter(|&&op| op == op::END_BUFFER).count(),
        1
    );
}
