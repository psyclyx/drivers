//! Digital interfaces, module events and AV timer drift.
mod common;
use common::{Memory, config, endpoint, iface, sim, words};
use hw::time::{ms, us};
use q6::{
    Direction, Layout,
    afe::{
        self, Display, EventKind, Report,
        spdif::{Channel, Dialect, Input, Mode, Signal, State as SignalState, Status},
    },
    avcs::Build,
};
use q6audio::{
    DeviceState, Error, Events, Fault, FrontEnd, Invalid, Payload, Result, Spdif, State,
    Unsupported,
};
use q6audio_model::{Fault as Inject, Port};
const SET: u32 = 0x0001_00fa;
const REG: u32 = afe::AFE_PORT_CMD_MOD_EVENT_CFG;
const START: u32 = afe::AFE_PORT_CMD_DEVICE_START;
const STOP: u32 = afe::AFE_PORT_CMD_DEVICE_STOP;
const INPUT: Mode<'static> = Mode::Input(Input::Coaxial);
const SIGNAL: Signal = Signal {
    state: SignalState::Active,
    rate: 44_100,
    data: afe::Data::Pcm,
    status: [8, 2, 3, 4, 5, 6],
};
const REJECT: Error = Error::Device(Fault::Status(12));
fn port(id: u16) -> afe::Port {
    afe::Port::new(id).unwrap()
}
fn spdif(id: u16) -> Spdif {
    Spdif::new(port(id)).unwrap()
}
fn status() -> Status {
    Status::linux([0xff; 24])
}
fn display() -> Display {
    Display::new(
        afe::Media {
            channels: 6,
            ..iface().media
        },
        1,
        0,
    )
    .unwrap()
}

#[test]
fn display_sequence_and_old_dsp() {
    for layout in [Layout::Instances, Layout::Legacy] {
        for fail in [None, Some(3)] {
            let s = sim();
            let mut mem = Memory::default();
            let mut c = mem.attach(q6audio::Config { layout, ..config() });
            let mut link = Port(&s);
            let mut client = c.bind(&mut link);
            s.run(client.start(&s)).unwrap();
            let mut fe = FrontEnd::new(port(0x6020));
            let plan = display().custom(0x12, 7).unwrap();
            if let Some(code) = fail {
                s.with_device(|m, _| m.inject(Inject::Reject(code)));
            }
            assert_eq!(
                s.run(fe.display(&s, &mut client, plan, true)),
                Ok(fail.is_none())
            );
            assert_eq!(fe.state(), DeviceState::Configured);
            s.run(fe.start(&s, &mut client)).unwrap();
            assert_eq!(
                s.run(fe.display(&s, &mut client, plan, true)),
                Err(Error::Invalid(Invalid::Busy))
            );
            s.with_device(|m, _| {
                let b = &m.configured[&fe.port().id()];
                assert_eq!(b[6], 0x12);
                if fail.is_none() {
                    for (id, v) in [(0x0001_02b5, 0), (0x0001_02b6, 1)] {
                        let key = q6::Id::new(afe::AFE_MODULE_AUDIO_DEV_INTERFACE, id);
                        assert_eq!(
                            m.parameter(apr::service::AFE, fe.port().id(), key).unwrap(),
                            words(&[1, v])
                        );
                    }
                }
                assert_eq!(m.requests.last().unwrap().header.opcode, START);
            });
            s.run(fe.stop(&s, &mut client)).unwrap();
            c.stop(&s).unwrap();
        }
    }
}
#[test]
fn display_does_not_ignore_other_errors() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut link = Port(&s);
    let mut client = c.bind(&mut link);
    let mut wrong = FrontEnd::new(endpoint());
    let n = s.with_device(|m, _| m.accesses);
    assert!(
        s.run(wrong.display(&s, &mut client, display(), true))
            .is_err()
    );
    s.with_device(|m, _| assert_eq!(m.accesses, n));
    let mut fe = FrontEnd::new(port(0x6002));
    for (skip, code, legacy) in [(0, 3, false), (0, 12, true), (1, 3, true), (1, 2, false)] {
        s.with_device(|m, _| m.inject_after(SET, skip, Inject::Reject(code)));
        assert_eq!(
            s.run(fe.display(&s, &mut client, display(), legacy)),
            Err(Error::Device(Fault::Status(code)))
        );
        assert_eq!(fe.state(), DeviceState::Idle);
        assert!(s.run(fe.start(&s, &mut client)).is_err());
    }
    assert_eq!(
        s.run(fe.display(&s, &mut client, display(), false)),
        Ok(true)
    );
}

#[test]
fn both_status_encodings_and_masked_replacement() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut link = Port(&s);
    let mut client = c.bind(&mut link);
    let mut tx = spdif(0x5002);
    let first = status();
    s.run(tx.start(&s, &mut client, iface().media, Mode::Output(&first)))
        .unwrap();
    assert_eq!(tx.device().state(), DeviceState::Running);
    assert!(!tx.registered());
    assert_eq!(client.channel().owned(), 1);
    let mut second = Status {
        dialect: Dialect::Standard,
        channel: Channel::B,
        bits: [0x3c; 24],
        mask: [0xf0; 24],
    };
    s.run(tx.update(&s, &mut client, &second)).unwrap();
    second.channel = Channel::A;
    s.run(tx.update(&s, &mut client, &second)).unwrap();
    s.with_device(|m, _| {
        let data = &m.configured[&0x5002];
        assert_eq!(data.len(), 76);
        assert_eq!(&data[16..28], words(&[0, 0, 1]));
        let [a, b] = m.statuses[&0x5002];
        assert_eq!(a[0], 0x34);
        assert_eq!(a[1..], [0x30; 23]);
        assert_eq!(b, [0x30; 24]);
        let tail = m
            .requests
            .iter()
            .rev()
            .take(5)
            .map(|r| r.header.opcode)
            .collect::<Vec<_>>();
        assert_eq!(tail, [SET, SET, START, SET, SET]);
    });
    s.run(tx.stop(&s, &mut client)).unwrap();
    assert!(s.run(tx.update(&s, &mut client, &second)).is_err());
}

#[test]
fn bad_spdif_request_is_rejected_before_registration() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut rx = spdif(0x5001);
    assert!(Spdif::new(endpoint()).is_err());
    let count = s.with_device(|m, _| m.accesses);
    let media = iface().media;
    for (cfg, mode) in [
        (media, Mode::Output(&status())),
        (
            afe::Media {
                rate: 8000,
                ..media
            },
            INPUT,
        ),
        (afe::Media { bits: 32, ..media }, INPUT),
    ] {
        assert!(s.run(rx.start(&s, &mut client, cfg, mode)).is_err());
    }
    assert!(!rx.registered());
    assert_eq!(client.channel().owned(), 0);
    s.with_device(|m, _| assert_eq!(m.accesses, count));
}

#[test]
fn concurrent_inputs_and_signal_dispatch() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut link = Port(&s);
    let mut client = c.bind(&mut link);
    let mut first = spdif(0x5001);
    let mut second = spdif(0x5003);
    s.run(first.start(&s, &mut client, iface().media, INPUT))
        .unwrap();
    s.with_device(|m, _| {
        assert!(m.signal(0x5001, SIGNAL));
        assert!(!m.signal(0x5003, SIGNAL));
    });
    s.run(second.start(&s, &mut client, iface().media, Mode::Input(Input::Optical)))
        .unwrap();
    assert_eq!(client.channel().owned(), 4);
    let event = client.pop().unwrap();
    assert_eq!(first.signal(client.channel(), event), Ok(Some(SIGNAL)));
    assert_eq!(second.signal(client.channel(), event), Ok(None));
    s.with_device(|m, _| {
        assert_eq!(&m.configured[&0x5001][16..20], words(&[2]));
        assert_eq!(&m.configured[&0x5003][16..20], words(&[0]));
        assert!(m.signal(0x5003, SIGNAL));
    });
    let n = client.receive(&s).unwrap().unwrap();
    assert_eq!(second.signal(client.channel(), n), Ok(Some(SIGNAL)));
    assert!(s.run(second.update(&s, &mut client, &status())).is_err());
    s.run(first.stop(&s, &mut client)).unwrap();
    s.with_device(|m, _| assert!(!m.signal(0x5001, SIGNAL)));
    s.run(second.stop(&s, &mut client)).unwrap();
    c.stop(&s).unwrap();
}

#[test]
fn stale_event_filtering_and_zero_tokens() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut link = Port(&s);
    let mut client = c.bind(&mut link);
    let mut rx = spdif(0x5001);
    s.run(rx.start(&s, &mut client, iface().media, INPUT))
        .unwrap();
    s.with_device(|m, _| assert!(m.signal(0x5001, SIGNAL)));
    let mut old = client.receive(&s).unwrap().unwrap();
    s.run(rx.stop(&s, &mut client)).unwrap();
    assert_eq!(
        rx.signal(client.channel(), old),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(rx.start(&s, &mut client, iface().media, INPUT))
        .unwrap();
    assert_eq!(rx.signal(client.channel(), old), Ok(None));
    old.header.token = 0;
    assert_eq!(rx.signal(client.channel(), old), Ok(Some(SIGNAL)));
    old.header.destination.port = 0;
    assert_eq!(rx.signal(client.channel(), old), Ok(None));
    old.generation += 1;
    assert_eq!(
        rx.signal(client.channel(), old),
        Err(Error::Invalid(Invalid::Peer))
    );
    assert!(rx.after_reset(&s, &c).is_err());
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
    rx.after_reset(&s, &c).unwrap();
    assert!(!rx.registered());
    assert_eq!(rx.device().state(), DeviceState::Idle);
}

#[test]
fn registration_is_unique_and_dc_channel_count_depends_on_the_service() {
    for (api, n) in [(8, 2), (9, 4)] {
        let s = sim();
        s.with_device(|m, _| m.config().afe_api = api);
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let kind = EventKind::speaker(c.firmware().afe);
        let id = port(0xb005);
        let mut e = Events::new(id, kind).unwrap();
        let mut dupe = Events::new(id, kind).unwrap();
        assert_eq!(e.kind(), kind);
        assert_eq!(e.port(), id);
        assert!(Events::new(endpoint(), kind).is_err());
        s.run(e.register(&s, &mut c.bind(&mut Port(&s)))).unwrap();
        assert_eq!(c.stop(&s), Err(Error::Invalid(Invalid::Busy)));
        let mut link = Port(&s);
        let mut client = c.bind(&mut link);
        assert_eq!(
            s.run(e.register(&s, &mut client)),
            Err(Error::Invalid(Invalid::Busy))
        );
        assert_eq!(s.run(dupe.register(&s, &mut client)), Err(REJECT));
        assert_eq!(client.channel().owned(), 1);
        s.with_device(|m, _| {
            assert!(!m.dc(id.id(), n, 1 << n));
            assert!(m.dc(id.id(), n, 2));
        });
        let mut notice = client.receive(&s).unwrap().unwrap();
        assert_eq!(
            e.report(client.channel(), notice),
            Ok(Some(Report::Dc {
                channels: n,
                mask: 2
            }))
        );
        notice.payload = Payload::ProxyDone(0, 0);
        assert_eq!(e.report(client.channel(), notice), Ok(None));
        s.run(e.unregister(&s, &mut client)).unwrap();
        s.with_device(|m, _| assert!(!m.dc(id.id(), n, 2)));
        c.stop(&s).unwrap();
    }
}

#[test]
fn firmware_event_errors() {
    for (module, length, ok) in [
        (7, 0, true),
        (0x0001_0251, 25, false),
        (0x0001_0251, 0, false),
    ] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let h = apr::Header::adsp(apr::service::AFE, 1, 1, 0, 0).response(afe::AFE_PORT_MOD_EVENT);
        let mut bytes = [0; 64];
        let n = h
            .encode(
                &mut bytes,
                &words(&[1, 0x5001, module, 0, 0x0001_010e, length]),
            )
            .unwrap();
        s.with_device(|m, _| m.push(&bytes[..n]));
        let got = c.bind(&mut Port(&s)).receive(&s);
        if ok {
            assert_eq!(got, Ok(None));
            assert_eq!(c.state(), State::Running);
        } else {
            assert_eq!(got, Err(Error::Device(Fault::Payload(q6::Error::Length))));
            assert_eq!(c.state(), State::Failed);
        }
    }
}

#[test]
fn retries_hold_only_the_acknowledged_registration() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut link = Port(&s);
    let mut client = c.bind(&mut link);
    let mut rx = spdif(0x5001);
    for (op, owned) in [(REG, 0), (SET, 1), (START, 1)] {
        s.with_device(|m, _| m.inject_on(op, Inject::Reject(12)));
        assert_eq!(
            s.run(rx.start(&s, &mut client, iface().media, INPUT)),
            Err(REJECT)
        );
        assert_eq!(client.channel().owned(), owned);
        assert_eq!(rx.registered(), owned != 0);
    }
    s.run(rx.start(&s, &mut client, iface().media, INPUT))
        .unwrap();
    for (op, owned) in [(REG, 2), (STOP, 1)] {
        s.with_device(|m, _| m.inject_on(op, Inject::Reject(12)));
        assert_eq!(s.run(rx.stop(&s, &mut client)), Err(REJECT));
        assert_eq!(client.channel().owned(), owned);
        assert_eq!(rx.registered(), owned == 2);
    }
    s.run(rx.stop(&s, &mut client)).unwrap();
    c.stop(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(
            m.requests.iter().filter(|r| r.header.opcode == REG).count(),
            4
        );
    });
}

#[test]
fn unwind_after_rejected_channel_status_or_input_config() {
    for id in [0x5000, 0x5001] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut link = Port(&s);
        let mut client = c.bind(&mut link);
        let mut sp = spdif(id);
        let tx = status();
        let mode = if id == 0x5000 {
            Mode::Output(&tx)
        } else {
            INPUT
        };
        s.with_device(|m, _| m.inject_after(SET, usize::from(id == 0x5000), Inject::Reject(12)));
        assert_eq!(
            s.run(sp.start(&s, &mut client, iface().media, mode)),
            Err(REJECT)
        );
        assert_eq!(sp.device().state(), DeviceState::Idle);
        assert_eq!(sp.registered(), id == 0x5001);
        s.run(sp.stop(&s, &mut client)).unwrap();
        s.with_device(|m, _| {
            assert!(!m.running.contains(&id) && !m.subscribed(id, EventKind::Spdif));
        });
        c.stop(&s).unwrap();
    }
}

#[test]
fn cancelled_registration_or_control_requires_controller_reset() {
    for (op, skip) in [(REG, 0), (SET, 0), (START, 0), (REG, 1), (STOP, 0)] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut rx = spdif(0x5003);
        s.with_device(|m, _| m.inject_after(op, skip, Inject::Missing));
        assert!(
            s.run_within(us(60), async {
                let mut link = Port(&s);
                let mut client = c.bind(&mut link);
                rx.start(&s, &mut client, iface().media, INPUT)
                    .await
                    .unwrap();
                rx.stop(&s, &mut client).await.unwrap();
            })
            .is_none()
        );
        assert_eq!(c.state(), State::Failed);
        assert!(s.run(rx.stop(&s, &mut c.bind(&mut Port(&s)))).is_err());
        s.with_device(|m, _| m.reset());
        c.after_reset(&s).unwrap();
        rx.after_reset(&s, &c).unwrap();
        assert_eq!(rx.device().state(), DeviceState::Idle);
        assert!(!rx.registered());
    }
}

fn pll() -> Build {
    Build {
        major: 2,
        minor: 9,
        branch: 3,
        subbranch: 7,
    }
}
#[test]
fn av_timer_resync_drift_and_pll_gate() {
    for layout in [Layout::Legacy, Layout::Instances] {
        let s = sim();
        s.with_device(|m, _| {
            m.config().build = pll();
            m.config().afe_api = 10;
        });
        let mut mem = Memory::default();
        let mut c = mem.attach(q6audio::Config { layout, ..config() });
        let mut link = Port(&s);
        let mut client = c.bind(&mut link);
        s.run(client.start(&s)).unwrap();
        let mut fe = FrontEnd::new(port(0x6020));
        assert!(s.run(fe.timing(&s, &mut client)).is_err());
        for _ in 0..2 {
            s.run(fe.display(&s, &mut client, display(), false))
                .unwrap();
            s.run(fe.start(&s, &mut client)).unwrap();
            let a = s.run(fe.timing(&s, &mut client)).unwrap();
            assert!(a.resync);
            assert_eq!(a.direction, Direction::Playback);
            s.advance(ms(101));
            s.with_device(|m, _| {
                m.drift.insert(fe.port().id(), -15);
            });
            let b = s.run(fe.timing(&s, &mut client)).unwrap();
            assert!(!b.resync);
            assert_eq!(b.timestamp, a.timestamp + 100_000);
            assert_eq!(b.drift, -15);
            for correction in [Some(-740), None] {
                s.run(fe.adjust(&s, &mut client, "LPAPLL2", correction))
                    .unwrap();
                s.with_device(|m, _| {
                    let data = m
                        .parameter(apr::service::AFE, 0, afe::CLOCK_ADJUST)
                        .unwrap();
                    assert_eq!(
                        &data[..8],
                        words(&[
                            correction.unwrap_or(0).cast_unsigned(),
                            u32::from(correction.is_none())
                        ])
                    );
                });
            }
            s.run(fe.stop(&s, &mut client)).unwrap();
        }
    }
}
#[test]
fn capture_timing_and_missing_pll_firmware_support() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut link = Port(&s);
    let mut client = c.bind(&mut link);
    let mut rx = spdif(0x5001);
    s.run(rx.start(&s, &mut client, iface().media, INPUT))
        .unwrap();
    let a = s.run(rx.device().timing(&s, &mut client)).unwrap();
    assert_eq!(a.direction, Direction::Capture);
    assert_eq!(
        s.run(rx.device().adjust(&s, &mut client, "CLK", None)),
        Err(Error::Unsupported(Unsupported::Clock))
    );
    s.with_device(|m, _| m.inject(Inject::Payload));
    assert!(matches!(
        s.run(rx.device().timing(&s, &mut client)),
        Err(Error::Device(Fault::Payload(_)))
    ));
}

fn run(at: usize) -> (usize, Result<()>) {
    let s = sim();
    s.with_device(|m, _| {
        m.config().build = pll();
        m.config().afe_api = 10;
        m.vanish_at(at);
    });
    let mut mem = Memory::default();
    let mut c = mem.attach(config());
    let r = s
        .run_within(ms(100), async {
            let mut link = Port(&s);
            let mut client = c.bind(&mut link);
            client.start(&s).await?;
            let mut tx = spdif(0x5000);
            let mut rx = spdif(0x5001);
            let mut fe = FrontEnd::new(port(0x6020));
            let mut events = Events::new(port(0xb005), EventKind::SpeakerV4)?;
            events.register(&s, &mut client).await?;
            rx.start(&s, &mut client, iface().media, INPUT).await?;
            tx.start(&s, &mut client, iface().media, Mode::Output(&status()))
                .await?;
            fe.display(&s, &mut client, display(), false).await?;
            fe.start(&s, &mut client).await?;
            s.with_device(|m, _| {
                assert!(m.signal(0x5001, SIGNAL));
                assert!(m.dc(0xb005, 2, 1));
            });
            tx.update(&s, &mut client, &status()).await?;
            let n = client.pop().unwrap();
            assert_eq!(rx.signal(client.channel(), n)?, Some(SIGNAL));
            let n = client.pop().unwrap();
            assert_eq!(
                events.report(client.channel(), n)?,
                Some(Report::Dc {
                    channels: 2,
                    mask: 1
                })
            );
            fe.timing(&s, &mut client).await?;
            fe.adjust(&s, &mut client, "CLK", Some(20)).await?;
            fe.adjust(&s, &mut client, "CLK", None).await?;
            fe.stop(&s, &mut client).await?;
            tx.stop(&s, &mut client).await?;
            rx.stop(&s, &mut client).await?;
            events.unregister(&s, &mut client).await?;
            c.stop(&s)
        })
        .unwrap();
    (s.with_device(|m, _| m.accesses), r)
}
#[test]
fn removal() {
    let (count, r) = run(usize::MAX);
    r.unwrap();
    println!("{count} digital AFE packet accesses");
    for at in 1..=count {
        assert_eq!(run(at), (at, Err(Error::Gone)));
    }
}
