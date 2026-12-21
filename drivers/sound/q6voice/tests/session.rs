//! Real APR request sequences through a bidirectional CVD peer.
mod common;
use common::{APP, GRAPH, MONO, VOIP, attach, cfg, host, opened, ops, sink};
use hw::time::ms;
use q6::{
    Id, Layout, Parameter,
    voice::{
        Command, Control, Direction, Event, Focus, Format, Path, Property, Rate, Recording,
        Service, State as Call, Target, Tone, Tty, Version, id, opcode as op,
    },
};
use q6voice::{Completion, Controller, Error, Fault, Invalid, Options, State, Step};
use q6voice_model::{Fault as Inject, Port};
#[test]
fn modem_call_with_hold_and_standby() {
    let s = host();
    s.with_device(|m, _| {
        m.link.accepted = true;
        m.link.busy = 2;
        m.link.delay = 1;
        m.link.inject(op::PASSIVE_MANAGER, Inject::Stale);
    });
    let mut buf = [0; 512];
    let mut c = attach(&mut buf);
    s.run_within(ms(100), async {
        let mut p = Port(&s);
        let mut b = c.bind(&mut p, sink);
        assert_eq!(b.start(&s).await.unwrap(), Version::V24);
        b.open(&s).await.unwrap();
        b.graph(&s, GRAPH).await.unwrap();
        b.run(&s, Options::LINUX).await.unwrap();
        assert!(b.controller().session().ready());
        for call in [Call::Standby, Call::Running, Call::Paused, Call::Running] {
            assert_eq!(
                b.execute(&s, Command::State(call)).await,
                Ok(Completion::Done)
            );
            assert_eq!(b.controller().session().call, call);
        }
        b.stop(&s).await.unwrap();
    })
    .unwrap();
    assert_eq!(c.state(), State::Stopped);
    let cmds = ops(&s);
    assert_eq!(
        cmds,
        [
            op::VERSION,
            op::PASSIVE_MANAGER,
            op::PASSIVE_STREAM,
            op::DUAL,
            op::PROCESSOR_V3,
            op::SET_V2,
            op::SET_V2,
            op::SET_V3,
            op::SET_V3,
            op::COMMIT,
            op::ENABLE,
            op::ATTACH_PROCESSOR,
            op::TTY,
            op::START,
            op::STANDBY,
            op::START,
            op::PAUSE,
            op::START,
            op::STOP,
            op::DETACH_PROCESSOR,
            op::DISABLE,
            op::DESTROY,
            op::DESTROY,
            op::DESTROY
        ]
    );
    s.with_device(|m, _| {
        assert!(m.session(APP).clean());
        assert_eq!(m.link.requests[3].payload, [1]);
        let mut token = 0;
        for r in &m.link.requests {
            assert!(r.header.token > token);
            token = r.header.token;
            assert_eq!(r.header.source.port, APP);
        }
    });
}
#[test]
fn private_vocoder_programs_network_rates_and_audio_controls() {
    let s = host();
    let mut buf = [0; 512];
    let mut c = Controller::control_only(APP, VOIP, cfg(), &mut buf).unwrap();
    s.run(async {
        let mut p = Port(&s);
        let mut b = c.bind(&mut p, sink);
        b.start(&s).await.unwrap();
        b.open(&s).await.unwrap();
        b.graph(&s, GRAPH).await.unwrap();
        let options = Options {
            rate: Some(Rate::Wideband(4)),
            dtx: Some(true),
            hd: true,
            dtmf: true,
            microphone: true,
            volume: Some((11, 70)),
            mute: Some((false, 40)),
            tty: Tty::Vco,
            ..Options::LINUX
        };
        b.run(&s, options).await.unwrap();
        for cmd in [
            Command::Playback(Some(0x8005)),
            Command::Record(Some(Recording::Mixed(u16::MAX))),
            Command::Mute(Target::Processor, Direction::Rx, true, 10),
        ] {
            b.execute(&s, cmd).await.unwrap();
        }
        let live = b.controller().session();
        assert!(
            live.enabled
                && live.stream_bound
                && live.processor_bound
                && !live.dual
                && live.hd
                && live.dtmf
                && live.activity
                && live.playback
                && live.recording
        );
        let sequence = ops(&s);
        assert!(sequence.windows(7).any(|v| v
            == [
                op::CAL_NETWORK,
                op::CAL_MEDIA,
                op::MEDIA,
                op::AMR_WB,
                op::DTX,
                op::CAL_NETWORK,
                op::TIMING
            ]));
        b.stop(&s).await.unwrap();
    });
    let commands = ops(&s);
    assert!(
        commands
            .windows(4)
            .any(|v| v == [op::END_PLAY, op::END_RECORD, op::HD_OFF, op::STOP])
    );
    assert!(commands.contains(&op::DETACH_STREAM));
    s.with_device(|m, _| assert!(m.session(APP).clean()));
}
#[test]
fn revision_and_cvp_api_are_independent() {
    for (version, api, device, channels, media, commit) in [
        (Version::Legacy, 0, op::PROCESSOR_V2, false, false, false),
        (Version::V21, 1, op::PROCESSOR_V2, false, false, false),
        (Version::V22, 1, op::PROCESSOR_V3, true, false, true),
        (Version::V23, 1, op::PROCESSOR_V3, true, true, true),
        (Version::V24, 2, op::PROCESSOR_V3, false, true, true),
    ] {
        let s = host();
        s.with_device(|m, _| m.version = version);
        let mut buf = [0; 256];
        let mut c = Controller::control_only(
            APP,
            Control::VOLTE,
            q6voice::Config {
                cvp_api: api,
                ..cfg()
            },
            &mut buf,
        )
        .unwrap();
        s.run(async {
            let mut p = Port(&s);
            let mut b = c.bind(&mut p, sink);
            assert_eq!(b.start(&s).await, Ok(version));
            b.open(&s).await.unwrap();
            b.graph(&s, GRAPH).await.unwrap();
            b.run(&s, Options::LINUX).await.unwrap();
            b.stop(&s).await.unwrap();
        });
        let cmd = ops(&s);
        assert!(cmd.contains(&device));
        assert_eq!(cmd.contains(&op::CHANNELS), channels);
        assert_eq!(cmd.contains(&op::SET_V3), media);
        assert_eq!(cmd.contains(&op::COMMIT), commit);
    }
}
#[test]
fn stereo_mixer_reference_and_device_change() {
    let s = host();
    let mut buf = [0; 256];
    let mut c = opened(&s, &mut buf);
    let mut graph = GRAPH;
    graph.device.reference = Some(4);
    graph.reference = Some(MONO);
    graph.rx = Format {
        channels: &[1, 2],
        ..MONO
    };
    s.run(async {
        let mut p = Port(&s);
        let mut b = c.bind(&mut p, sink);
        b.graph(&s, graph).await.unwrap();
        b.run(&s, Options::LINUX).await.unwrap();
        s.with_device(|m, _| {
            let remote = m.session(APP);
            let get = |module, param| {
                remote
                    .parameter(Service::Processor, Id::new(module, param))
                    .unwrap()
            };
            assert_eq!(&get(id::GENERIC, id::EC_MEDIA)[..4], 4u32.to_le_bytes());
            assert_eq!(&get(id::MFC, id::COEFFICIENT)[14..18], &[0, 64, 0, 64]);
            assert_eq!(get(id::MFC, id::MFC_OUTPUT).len(), 72);
        });
        assert_eq!(
            b.graph(&s, GRAPH).await,
            Err(Error::Invalid(Invalid::State))
        );
        let handle = b.controller().session().processor;
        b.pause_device(&s).await.unwrap();
        b.graph(&s, GRAPH).await.unwrap();
        b.execute(&s, Command::State(Call::Running)).await.unwrap();
        assert_eq!(b.controller().session().processor, handle);
        assert_eq!(b.controller().session().device, Some(GRAPH.device));
        b.stop(&s).await.unwrap();
    });
    assert_eq!(ops(&s).iter().filter(|&&op| op == op::DEVICE_V3).count(), 1);
}
#[test]
fn module_properties_and_focus() {
    let s = host();
    let mut buf = [0; 256];
    let mut c = opened(&s, &mut buf);
    let focus = Focus {
        angles: [0, 90, 180, 270, 0, 0, 0, 0],
        enables: [1, 0, 1, 0, 0, 0, 0, 0],
        gain_step: 2,
    };
    let slow = Id {
        module: id::SLOW_TALK,
        instance: 1,
        parameter: id::ENABLE,
    };
    s.run(async {
        let mut p = Port(&s);
        let mut b = c.bind(&mut p, sink);
        b.graph(&s, GRAPH).await.unwrap();
        b.execute(
            &s,
            Command::Ui(
                Layout::Instances,
                Parameter {
                    id: slow,
                    data: &[1, 0, 0, 0],
                },
            ),
        )
        .await
        .unwrap();
        b.execute(
            &s,
            Command::Set(
                Target::Processor,
                Layout::Instances,
                Property::Enable(slow, false),
            ),
        )
        .await
        .unwrap();
        b.execute(&s, Command::Focus(focus)).await.unwrap();
        assert_eq!(
            b.execute(&s, Command::GetFocus).await,
            Ok(Completion::Focus(focus))
        );
        s.with_device(|m, _| {
            let session = m.session(APP);
            assert_eq!(
                session.parameter(Service::Stream, slow).unwrap(),
                [1, 0, 0, 0]
            );
            assert_eq!(session.parameter(Service::Processor, slow).unwrap(), [0; 4]);
        });
        b.stop(&s).await.unwrap();
    });
}
#[test]
fn microphone_tone_and_ready_events_during_command() {
    let s = host();
    let mut buf = [0; 256];
    let mut c = opened(&s, &mut buf);
    let mut tones = Vec::new();
    s.with_device(|m, _| {
        m.event(
            APP,
            Service::Manager,
            op::ACTIVITY,
            &id::MIC_BREAK.to_le_bytes(),
        );
        m.event(APP, Service::Stream, op::TONE, &[0xb9, 2, 0xb9, 4]);
        m.event(APP, Service::Stream, op::READY, &[]);
    });
    s.run(async {
        let mut p = Port(&s);
        let mut notices = |e: Event<'_>| {
            if let Event::Tone(t) = e {
                tones.push(t);
            }
        };
        let mut b = c.bind(&mut p, &mut notices);
        b.execute(&s, Command::Dtmf(true)).await.unwrap();
        assert_eq!(b.controller().microphone_broken(), Some(true));
        assert_eq!(b.controller().ready(), Some(true));
        s.with_device(|m, _| {
            m.event(
                APP,
                Service::Manager,
                op::ACTIVITY,
                &id::MIC_RESTORED.to_le_bytes(),
            );
        });
        assert_eq!(b.step(&s), Ok(Step::Event));
        assert_eq!(b.controller().microphone_broken(), Some(false));
        b.stop(&s).await.unwrap();
    });
    assert_eq!(
        tones,
        [Tone {
            low: 697,
            high: 1209
        }]
    );
}
#[test]
fn rejected_topology_commit_leaves_a_cleanly_stoppable_processor() {
    let s = host();
    let mut buf = [0; 256];
    let mut c = opened(&s, &mut buf);
    s.with_device(|m, _| m.link.inject(op::COMMIT, Inject::Reject(5)));
    s.run(async {
        let mut p = Port(&s);
        let mut b = c.bind(&mut p, sink);
        assert_eq!(
            b.graph(&s, GRAPH).await,
            Err(Error::Device(Fault::Status(5)))
        );
        assert!(!b.controller().session().committed);
        assert!(b.controller().session().processor.is_some());
        assert_eq!(
            b.run(&s, Options::LINUX).await,
            Err(Error::Invalid(Invalid::State))
        );
        b.stop(&s).await.unwrap();
    });
    s.with_device(|m, _| assert!(m.session(APP).clean()));
}
#[test]
fn local_validation_precedes_remote_changes() {
    let s = host();
    let mut buf = [0; 100];
    let mut c = opened(&s, &mut buf);
    let before = ops(&s);
    let mut graph = GRAPH;
    graph.reference = Some(MONO);
    s.run(async {
        let mut p = Port(&s);
        let mut b = c.bind(&mut p, sink);
        assert_eq!(
            b.graph(&s, graph).await,
            Err(Error::Invalid(Invalid::Connection))
        );
        graph.reference = None;
        graph.rx = Format {
            channels: &[1, 2],
            ..MONO
        };
        assert_eq!(
            b.graph(&s, graph).await,
            Err(Error::Invalid(Invalid::Request(q6::Error::Short)))
        );
        assert!(
            b.try_submit(&s, Command::Attach(Target::Stream, 4))
                .is_err()
        );
        assert!(
            b.try_submit(
                &s,
                Command::Set(
                    Target::Processor,
                    Layout::Legacy,
                    Property::Channels(Path::Rx, MONO)
                )
            )
            .is_err()
        );
        assert!(b.try_submit(&s, Command::State(Call::Running)).is_err());
        assert!(b.try_submit(&s, Command::Manager(VOIP)).is_err());
        assert_eq!(ops(&s), before);
        b.stop(&s).await.unwrap();
    });
}
