//! Full-duplex device routing, sidetone controls and session clocks.
mod common;
use common::{Memory, config, fmt, id, iface, open, sim};
use hw::time::{ms, us};
use q6::{
    Direction::{self, Capture, Playback},
    Id, Layout, Service,
    adm::{self, Matrix, Path},
    afe,
    asm::{
        self, Bridge, Link, Operation, Performance, Start, Timestamp, codec,
        sync::{self, Setting},
    },
    pcm::Version,
};
use q6audio::{
    Error, Fault, FrontEnd, Invalid, Loopback, Processor, Result, Sidetone, State, Stream,
    StreamState, Window,
};
use q6audio_model::{Fault as Inject, Port};

fn tx() -> afe::Port {
    afe::CodecDma::Transmit(0).port().unwrap()
}
fn rx() -> afe::Port {
    afe::CodecDma::Receive(0).port().unwrap()
}
fn proc_cfg(path: Path, port: afe::Port) -> adm::Open {
    adm::Open::single(
        adm::Version::V8,
        path,
        Performance::Legacy,
        0,
        adm::Endpoint {
            port,
            rate: fmt().rate,
            bits: fmt().bits,
            channels: fmt().channels,
        },
    )
}
fn tone(enabled: bool) -> Sidetone<'static> {
    Sidetone {
        enabled,
        gain: 0x1000,
        filter: Some(afe::Iir {
            module: afe::SIDETONE_FILTER,
            enabled: true,
            stages: 7,
            pregain: 0x2000,
            coefficients: &[0x8c; 154],
        }),
    }
}

fn route(vanish: Option<usize>, low_latency: bool) -> (Result<()>, usize) {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.attach(config());
    let mut link = Loopback::pcm(id(), 0, 16, low_latency).unwrap();
    let mut source = FrontEnd::new(tx());
    let mut sink = FrontEnd::new(rx());
    let mut txp = Processor::new(tx());
    let mut rxp = Processor::new(rx());
    if let Some(i) = vanish {
        s.with_device(|m, _| m.vanish_at(i));
    }
    let result = s
        .run_within(ms(100), async {
            let mut p = Port(&s);
            let mut client = c.bind(&mut p);
            client.start(&s).await?;
            source
                .configure(
                    &s,
                    &mut client,
                    afe::Config {
                        port: tx(),
                        ..iface()
                    },
                )
                .await?;
            sink.configure(&s, &mut client, iface()).await?;
            source.start(&s, &mut client).await?;
            sink.start(&s, &mut client).await?;
            source.sidetone(&s, &mut client, &sink, tone(true)).await?;
            s.with_device(|m, _| {
                assert_eq!(m.paths[&(tx().id(), rx().id())], 2);
                assert_eq!(m.gains[&(tx().id(), rx().id())], 0x1000);
                let cfg = m
                    .parameter(
                        Service::Afe.id(),
                        tx().id(),
                        Id::new(afe::SIDETONE_FILTER, 0x0001_0204),
                    )
                    .unwrap();
                assert_eq!(cfg.len(), 160);
                assert_eq!(&cfg[158..], &[0, 0]);
            });
            source.sidetone(&s, &mut client, &sink, tone(false)).await?;
            source.loopback(&s, &mut client, &sink, 1, true).await?;
            source.loopback(&s, &mut client, &sink, 1, false).await?;
            txp.open(&s, &mut client, proc_cfg(Path::Live, tx()))
                .await?;
            rxp.open(&s, &mut client, proc_cfg(Path::Playback, rx()))
                .await?;
            link.open(&s, &mut client).await?;
            link.route(&s, &mut client, Capture, &[&txp]).await?;
            link.route(&s, &mut client, Playback, &[&rxp]).await?;
            for setting in [
                Setting::Local(true),
                Setting::Recover(true),
                Setting::Smooth(true),
            ] {
                link.session().sync(&s, &mut client, setting).await?;
            }
            assert_eq!(client.channel().owned(), 5);
            link.run(&s, &mut client, Start::Delay(75)).await?;
            s.with_device(|m, cx| {
                assert_eq!(m.paths.len(), 0);
                let remote = m.streams[&id().port()];
                assert_eq!(remote.link.unwrap().bridge, Bridge::pcm(low_latency));
                let state = remote.mixer;
                assert_eq!((state.start, state.end), (Some(i64::MIN), Some(i64::MAX)));
                assert!(state.local && state.recover && state.smooth);
                assert_eq!(m.routes[&(1, 2)], [0]);
                assert_eq!(m.routes[&(0, 2)], [1]);
                m.input.extend([1, 2, 3, 4]);
                assert!(!m.forward(id(), cx.now(), 4));
            });
            s.advance(us(100));
            s.with_device(|m, cx| {
                assert!(m.forward(id(), cx.now(), 4));
                assert_eq!(m.output, [1, 2, 3, 4]);
            });
            let sample = link.session().clock(&s, &mut client).await?;
            assert_eq!(
                (sample.session, sample.render, sample.timestamp),
                (25, 100, 100)
            );
            assert!(sample.timestamp_flag);
            link.pause(&s, &mut client).await?;
            link.suspend(&s, &mut client).await?;
            link.run(&s, &mut client, Start::Immediate).await?;
            link.pause(&s, &mut client).await?;
            link.flush(&s, &mut client).await?;
            link.close(&s, &mut client).await?;
            txp.close(&s, &mut client).await?;
            rxp.close(&s, &mut client).await?;
            source.stop(&s, &mut client).await?;
            sink.stop(&s, &mut client).await?;
            c.stop(&s)
        })
        .expect("bounded device loopback");
    let accesses = s.with_device(|m, _| m.accesses);
    if result.is_ok() {
        assert_eq!(c.owned(), 0);
        assert_eq!(link.session().state(), StreamState::Closed);
        s.with_device(|m, _| {
            assert!(m.routes.values().all(Vec::is_empty));
            assert!(m.streams.is_empty() && m.running.is_empty() && m.processors.is_empty());
        });
    } else {
        s.with_device(|m, _| m.reset());
        c.after_reset(&s).unwrap();
        link.recover(&s, &c).unwrap();
        txp.after_reset(&s, &c).unwrap();
        rxp.after_reset(&s, &c).unwrap();
        source.after_reset(&s, &c).unwrap();
        sink.after_reset(&s, &c).unwrap();
    }
    (result, accesses)
}

#[test]
fn loopback_with_calibration_and_removal() {
    let (result, n) = route(None, true);
    result.unwrap();
    println!("AFE sidetone and both loopback matrices {n} accesses");
    for mark in 1..=n {
        let (error, count) = route(Some(mark), true);
        assert_eq!(error, Err(Error::Gone), "at {mark}");
        assert_eq!(count, mark);
    }
    route(None, false).0.unwrap();
}

fn link(bridge: Bridge) -> Link {
    Link {
        stream: id(),
        bridge,
        topology: 99,
        bits: 24,
    }
}

#[test]
fn transcode_has_distinct_routes_and_one_lease() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut p = Port(&s);
    let mut client = c.bind(&mut p);
    let dig = afe::Port::new(0x5001).unwrap();
    let mut txp = Processor::new(dig);
    let mut rxp = Processor::new(rx());
    s.run(txp.open(&s, &mut client, proc_cfg(Path::CompressedCapture, dig)))
        .unwrap();
    s.run(rxp.open(&s, &mut client, proc_cfg(Path::Playback, rx())))
        .unwrap();
    for media in [codec::AC3, codec::EAC3, codec::DTS] {
        let config = link(Bridge::decoder(media));
        let mut path = Loopback::new(config, None).unwrap();
        assert_eq!(path.route_state(Capture), (Matrix::CompressedTx, false));
        assert_eq!(path.route_state(Playback), (Matrix::Rx, false));
        s.run(path.open(&s, &mut client)).unwrap();
        assert_eq!(client.channel().owned(), 3);
        assert_eq!(
            s.run(path.open(&s, &mut client)),
            Err(Error::Invalid(Invalid::Busy))
        );
        assert!(s.run(path.run(&s, &mut client, Start::Immediate)).is_err());
        assert_eq!(
            s.run(path.route(&s, &mut client, Capture, &[&rxp])),
            Err(Error::Invalid(Invalid::Endpoint))
        );
        s.run(path.route(&s, &mut client, Capture, &[&txp]))
            .unwrap();
        assert!(s.run(path.run(&s, &mut client, Start::Immediate)).is_err());
        s.run(path.route(&s, &mut client, Playback, &[&rxp]))
            .unwrap();
        s.run(path.run(&s, &mut client, Start::Immediate)).unwrap();
        s.with_device(|m, cx| {
            let remote = m.streams[&id().port()];
            assert_eq!(remote.link, Some(config));
            assert_eq!((remote.mixer.start, remote.mixer.end), (None, None));
            assert!(!m.forward(id(), cx.now(), 8));
            assert_eq!(m.routes[&(3, 2)], [0]);
            m.inject_on(adm::ADM_CMD_MATRIX_MAP_ROUTINGS_V5, Inject::Reject(7));
        });
        assert_eq!(
            s.run(path.close(&s, &mut client)),
            Err(Error::Device(Fault::Status(7)))
        );
        assert!(!path.route_state(Capture).1);
        assert!(path.route_state(Playback).1);
        let first = s.with_device(|m, _| m.requests.len());
        s.run(path.close(&s, &mut client)).unwrap();
        s.with_device(|m, _| assert_eq!(m.requests.len() - first, 2));
        assert_eq!(client.channel().owned(), 2);
    }
    s.run(txp.close(&s, &mut client)).unwrap();
    s.run(rxp.close(&s, &mut client)).unwrap();
    c.stop(&s).unwrap();
}

#[test]
fn invalid_bridge_and_window() {
    for bad in [
        Bridge::Memory(1, 2, false),
        Bridge::decoder(codec::TRUEHD),
        Bridge::Transcode(codec::AC3, Version::V3.id(), true),
    ] {
        assert!(Loopback::new(link(bad), None).is_err());
    }
    assert!(
        Loopback::new(
            link(Bridge::Loopback),
            Some(Window {
                start: 10,
                end: -10
            })
        )
        .is_err()
    );
    assert!(Loopback::pcm(id(), 0, 8, false).is_err());
}

#[test]
fn rejected_setup_resumes_only_unconfirmed_controls() {
    for stage in 0..3 {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut p = Port(&s);
        let mut client = c.bind(&mut p);
        let mut path = Loopback::new(
            link(Bridge::Loopback),
            Some(Window {
                start: -2000,
                end: 5000,
            }),
        )
        .unwrap();
        s.with_device(|m, _| match stage {
            0 => m.inject(Inject::Reject(12)),
            n => m.inject_after(sync::SET, n - 1, Inject::Reject(12)),
        });
        assert_eq!(
            s.run(path.open(&s, &mut client)),
            Err(Error::Device(Fault::Status(12)))
        );
        assert_eq!(client.channel().owned(), u32::from(stage != 0));
        if stage > 0 {
            assert_eq!(path.session().state(), StreamState::Open);
        }
        let sent = s.with_device(|m, _| m.requests.len());
        s.run(path.open(&s, &mut client)).unwrap();
        assert_eq!(path.session().state(), StreamState::Ready);
        s.with_device(|m, _| {
            assert_eq!(m.requests.len() - sent, 3 - stage);
            let mixer = m.streams[&id().port()].mixer;
            assert_eq!((mixer.start, mixer.end), (Some(-2000), Some(5000)));
        });
        assert_eq!(client.channel().owned(), 1);
        s.run(path.close(&s, &mut client)).unwrap();
        c.stop(&s).unwrap();
    }
}
#[test]
fn published_cancellation_requires_reset() {
    for stage in 0..3 {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut p = Port(&s);
        let mut client = c.bind(&mut p);
        let mut path = Loopback::pcm(id(), 1, 24, true).unwrap();
        s.with_device(|m, _| match stage {
            0 => m.inject(Inject::Missing),
            n => m.inject_after(sync::SET, n - 1, Inject::Missing),
        });
        assert!(s.run_within(us(50), path.open(&s, &mut client)).is_none());
        assert_eq!(client.channel().state(), State::Failed);
        assert!(s.run(path.open(&s, &mut client)).is_err());
        assert!(path.recover(&s, client.channel()).is_err() || stage == 0);
        s.with_device(|m, _| m.reset());
        c.after_reset(&s).unwrap();
        path.recover(&s, &c).unwrap();
        assert_eq!(path.session().state(), StreamState::Idle);
        let mut client = c.bind(&mut p);
        s.run(client.start(&s)).unwrap();
        s.run(path.open(&s, &mut client)).unwrap();
        s.run(path.close(&s, &mut client)).unwrap();
    }
}

#[test]
fn live_ports_filter_and_direction_preflight() {
    let s = sim();
    let mut mem = Memory::default();
    let mut cfg = config();
    cfg.layout = Layout::Legacy;
    let mut c = mem.attach(cfg);
    let mut p = Port(&s);
    let mut client = c.bind(&mut p);
    s.run(client.start(&s)).unwrap();
    let mut source = FrontEnd::new(tx());
    let mut sink = FrontEnd::new(rx());
    assert!(
        s.run(source.sidetone(&s, &mut client, &sink, tone(true)))
            .is_err()
    );
    for fe in [&mut source, &mut sink] {
        let cfg = afe::Config {
            layout: Layout::Legacy,
            port: fe.port(),
            ..iface()
        };
        s.run(fe.configure(&s, &mut client, cfg)).unwrap();
        s.run(fe.start(&s, &mut client)).unwrap();
    }
    let first = s.with_device(|m, _| m.requests.len());
    let mut settings = tone(true);
    settings.filter.as_mut().unwrap().coefficients = &[0; 100];
    assert!(
        s.run(source.sidetone(&s, &mut client, &sink, settings))
            .is_err()
    );
    assert!(
        s.run(sink.sidetone(&s, &mut client, &source, tone(true)))
            .is_err()
    );
    assert!(
        s.run(source.sidetone(&s, &mut client, &source, tone(true)))
            .is_err()
    );
    assert_eq!(s.with_device(|m, _| m.requests.len()), first);
    s.with_device(|m, _| m.inject_after(0x0001_00ef, 1, Inject::Reject(2)));
    assert_eq!(
        s.run(source.sidetone(&s, &mut client, &sink, tone(true))),
        Err(Error::Device(Fault::Status(2)))
    );
    s.with_device(|m, _| {
        assert_eq!(m.paths.len(), 0);
        assert!(
            m.parameter(
                Service::Afe.id(),
                tx().id(),
                Id::new(afe::SIDETONE_FILTER, 0x0001_0204)
            )
            .is_some()
        );
    });
    s.run(source.sidetone(&s, &mut client, &sink, tone(true)))
        .unwrap();
    s.run(source.sidetone(&s, &mut client, &sink, tone(false)))
        .unwrap();
    s.run(source.stop(&s, &mut client)).unwrap();
    s.run(sink.stop(&s, &mut client)).unwrap();
}

#[test]
fn both_matrix_clocks_pause_adjust_and_reject_bad_replies() {
    for direction in [Capture, Playback] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut p = Port(&s);
        let mut client = c.bind(&mut p);
        let mut stream = Stream::<_, 2>::new(s.alloc(4096, 4096), id(), direction, 128).unwrap();
        s.run(stream.pcm(&s, &mut client, open(direction), fmt()))
            .unwrap();
        let set = Setting::Smooth(true);
        let expected = if direction == Capture {
            Err(Error::Invalid(Invalid::Direction))
        } else {
            Ok(())
        };
        assert_eq!(s.run(stream.session().sync(&s, &mut client, set)), expected);
        s.run(stream.control().run(&s, &mut client, Start::Immediate))
            .unwrap();
        if direction == Playback {
            assert_eq!(
                s.run(stream.session().sync(&s, &mut client, set)),
                Err(Error::Invalid(Invalid::Busy))
            );
        }
        s.advance(us(300));
        let first = s.run(stream.session().clock(&s, &mut client)).unwrap();
        assert_eq!(first.session, 300);
        assert!(!first.timestamp_flag);
        s.run(
            stream
                .session()
                .timing(&s, &mut client, Operation::Adjust(-400)),
        )
        .unwrap();
        s.run(stream.control().pause(&s, &mut client)).unwrap();
        s.advance(us(50));
        let sample = s.run(stream.session().clock(&s, &mut client)).unwrap();
        assert_eq!((sample.session, sample.render), (-100, 350));
        let old = s
            .run(stream.session().timing(&s, &mut client, Operation::Time))
            .unwrap();
        assert_eq!(old.first.cast_signed(), sample.session);
        let tag = match direction {
            Direction::Playback => stream.try_write(
                &s,
                &mut client,
                &[0; 32],
                asm::Boundary {
                    timestamp: Timestamp::Time(1 << 40),
                    ..asm::Boundary::PCM
                },
            ),
            Direction::Capture => stream.try_read(&s, &mut client),
        }
        .unwrap()
        .unwrap();
        let sample = s.run(stream.session().clock(&s, &mut client)).unwrap();
        assert!(sample.timestamp_flag);
        assert_eq!(
            sample.timestamp,
            if direction == Playback { 1 << 40 } else { 350 }
        );
        let notice = client.pop().unwrap();
        assert_eq!(
            stream
                .complete(&s, client.channel(), notice)
                .unwrap()
                .unwrap()
                .tag,
            tag
        );
        for fault in [Inject::Payload, Inject::Zero] {
            s.with_device(|m, _| m.inject(fault));
            assert!(matches!(
                s.run(stream.session().clock(&s, &mut client)),
                Err(Error::Device(Fault::Payload(_)))
            ));
        }
        s.run(stream.close(&s, &mut client)).unwrap();
    }
}
