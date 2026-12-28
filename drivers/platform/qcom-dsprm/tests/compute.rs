//! Version negotiation, retained settings and unsolicited votes.
mod common;
use common::{config, fast, online, profile, table, world};
use hw::{
    ByteSource, Kind,
    time::{ms, us},
};
use qcom_dsprm::{
    Application, Command, Config, Controller, Corner, Error, Event, Fault, Invalid, Partition,
    Priority, Profile, Qos, State, Table, Thermal, Unsupported, Vtcm, Wait,
    wire::{self, Latency, Message},
};
use qcom_dsprm_model::{Fault as Peer, Host, Model, ModelConfig};
#[test]
fn initial_replay_order_and_restart() {
    let s = world();
    let mut host = Host::default();
    let mut c = Controller::new(config(), profile()).unwrap();
    for round in 0..2 {
        let mut p = Model::new(ModelConfig {
            busy: 3,
            ..ModelConfig::default()
        });
        assert!(!c.ready());
        s.run_within(ms(2), c.start(&mut p, &s, &mut host))
            .unwrap()
            .unwrap();
        assert_eq!(c.version(), 2);
        assert!(c.ready());
        assert_eq!(p.received.len(), 6);
        assert_eq!(p.received[0], p.partition.clone().unwrap());
        for (frame, feature) in p.received[1..].iter().zip([8, 6, 3, 11, 10]) {
            assert_eq!(frame.as_slice().u32_at(0), feature);
        }
        assert_eq!(p.priority, Some(5));
        assert!(p.active && p.camera);
        assert_eq!(p.corner, Corner::Nominal);
        assert_eq!(p.thermal, profile().thermal);
        if round == 0 {
            c.reset(&s, &mut host).unwrap();
        } else {
            c.stop(&s, &mut host).unwrap();
        }
        assert_eq!(c.version(), 0);
        assert_eq!(c.state(), State::Stopped);
    }
}
#[test]
fn version_one_and_optional_controls() {
    let s = world();
    let mut c = Controller::new(Config::LINUX, Profile::EMPTY).unwrap();
    let mut host = Host::default();
    let mut p = Model::new(ModelConfig {
        version: Some(1),
        ..ModelConfig::default()
    });
    s.run(c.start(&mut p, &s, &mut host)).unwrap();
    assert_eq!(
        c.begin(Command::Partition(Vtcm::Set, table())),
        Err(Error::Unsupported(Unsupported::Vtcm))
    );
    assert_eq!(
        c.begin(Command::Activity(true)),
        Err(Error::Unsupported(Unsupported::Limit))
    );
    p.post(Message::Limit(Corner::Turbo));
    assert_eq!(
        c.step(&mut p, &s, &mut host),
        Ok(Event::Refused(Kind::Unsupported))
    );
    s.run(c.finish(&mut p, &s, &mut host)).unwrap();
    assert_eq!(p.limit_ack, Some(Corner::Off));
    p.post(Message::Latency(Latency::Enable(10)));
    assert!(matches!(
        c.step(&mut p, &s, &mut host),
        Ok(Event::Ignored(_))
    ));
    c.stop(&s, &mut host).unwrap();
    assert!(Controller::new(Config::LINUX, profile()).is_err());
    let qos = Qos {
        latency_us: 0,
        max_hold_ms: 1,
        ticks_per_ms: 0,
    };
    assert!(
        Controller::new(
            Config {
                qos: Some(qos),
                ..Config::LINUX
            },
            Profile::EMPTY
        )
        .is_err()
    );
}
#[test]
fn qos_expiration_replacement_and_release() {
    let (s, mut c, mut p, mut host) = online();
    host.tick = 100;
    for tick in [300, 400] {
        p.post(Message::Latency(Latency::Enable(tick)));
        assert_eq!(
            c.step(&mut p, &s, &mut host),
            Ok(Event::Latency(Some(tick)))
        );
    }
    assert_eq!(host.latency, [Some(68)]);
    host.tick = 399;
    assert_eq!(c.step(&mut p, &s, &mut host), Ok(Event::Idle));
    assert_eq!(c.deadline(), Some(400));
    host.tick = 400;
    assert_eq!(c.step(&mut p, &s, &mut host), Ok(Event::Latency(None)));
    assert_eq!(host.latency, [Some(68), None]);
    for expired in [1, 400, 15_400, u64::MAX] {
        p.post(Message::Latency(Latency::Enable(expired)));
        assert_eq!(c.step(&mut p, &s, &mut host), Ok(Event::Latency(None)));
    }
    assert_eq!(host.latency.len(), 2);
    p.post(Message::Latency(Latency::Enable(530)));
    p.post(Message::Latency(Latency::Disable));
    p.post(Message::L3(100_000));
    for _ in 0..3 {
        c.step(&mut p, &s, &mut host).unwrap();
    }
    assert_eq!(host.latency, [Some(68), None, Some(68), None]);
    assert_eq!(host.l3, [Some(100_000)]);
    c.stop(&s, &mut host).unwrap();
    assert_eq!(host.l3, [Some(100_000), None]);
}
#[test]
fn peer_initiated_limit_requires_reply() {
    let (s, mut c, mut p, mut host) = online();
    p.post(Message::Limit(Corner::Svs));
    assert_eq!(c.step(&mut p, &s, &mut host), Ok(Event::Limit(Corner::Svs)));
    assert!(!c.ready());
    p.busy(2);
    assert_eq!(c.step(&mut p, &s, &mut host), Ok(Event::Blocked));
    assert_eq!(
        c.begin(Command::Camera(true)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.finish(&mut p, &s, &mut host)).unwrap();
    assert_eq!(p.limit_ack, Some(Corner::Svs));
    assert_eq!(host.limit, [Some(Corner::Svs)]);
    host.fail = Some(Kind::Device);
    p.post(Message::Limit(Corner::Turbo));
    assert_eq!(
        c.step(&mut p, &s, &mut host),
        Ok(Event::Refused(Kind::Device))
    );
    assert_eq!(c.step(&mut p, &s, &mut host), Ok(Event::Acknowledged));
    assert_eq!(p.limit_ack, Some(Corner::Off));
    c.stop(&s, &mut host).unwrap();
    assert_eq!(host.limit, [Some(Corner::Svs), None]);
}
#[test]
fn corner_and_activity_transitions() {
    let s = world();
    let mut p = Model::new(ModelConfig {
        allowed: Corner::Svs,
        ..ModelConfig::default()
    });
    let mut host = Host::default();
    let mut c = Controller::new(config(), Profile::EMPTY).unwrap();
    s.run(c.start(&mut p, &s, &mut host)).unwrap();
    for (request, expected) in [
        (Corner::Nominal, Corner::Svs),
        (Corner::LowSvs, Corner::LowSvs),
        (Corner::Off, Corner::Off),
    ] {
        p.post(Message::Corner(Corner::MinSvs));
        s.run(c.execute(&mut p, &s, &mut host, Command::Corner(request)))
            .unwrap();
        assert_eq!(c.profile().corner, expected);
    }
    for on in [true, false] {
        s.run(c.execute(&mut p, &s, &mut host, Command::Activity(on)))
            .unwrap();
        assert_eq!(c.profile().active, on);
    }
    c.stop(&s, &mut host).unwrap();
}
#[test]
fn thermal_and_partition_boundaries() {
    let (s, mut c, mut p, mut host) = online();
    assert!(
        c.begin(Command::Thermal(Thermal { hvx: 11, cdsp: 0 }))
            .is_err()
    );
    let mut bytes = [0xff; wire::EXTENDED + 2];
    assert_eq!(
        Command::Partition(Vtcm::Set, table()).write(&mut bytes),
        Ok(wire::EXTENDED)
    );
    assert_eq!(bytes.u32_at(0), 276);
    assert_eq!(bytes.u32_at(4), 2);
    assert_eq!(bytes.u32_at(8), 13);
    assert_eq!(bytes.u32_at(12), 1);
    assert_eq!(bytes[16..20], [2, 2, 0, 0]);
    assert_eq!(bytes[20..24], [1, 0, 0, 0]);
    assert_eq!(bytes.u32_at(24), 1024);
    assert_eq!(bytes[212..216], [255, 0, 3, 1]);
    assert_eq!(bytes[276..], [0xff; 2]);
    for op in [Vtcm::Set, Vtcm::Test, Vtcm::Remove] {
        s.run(c.execute(&mut p, &s, &mut host, Command::Partition(op, table())))
            .unwrap();
        assert_eq!(c.profile().table.is_some(), op != Vtcm::Remove);
    }
    p.inject(Peer::Reject(12));
    assert_eq!(
        s.run(c.execute(
            &mut p,
            &s,
            &mut host,
            Command::Partition(Vtcm::Set, table())
        )),
        Err(Error::Device(Fault::Vtcm(12)))
    );
    assert!(c.profile().table.is_none());
    assert!(c.ready());
}
#[test]
fn partition_validation() {
    let partition = Partition {
        id: 0,
        size: 1,
        flags: 0,
    };
    let application = Application {
        id: 1,
        partition: 0,
    };
    for entry in [
        Table {
            partitions: &[],
            applications: &[],
        },
        Table {
            partitions: &[partition; 2],
            applications: &[],
        },
        Table {
            partitions: &[partition; 17],
            applications: &[],
        },
        Table {
            partitions: &[partition],
            applications: &[application; 33],
        },
        Table {
            partitions: &[partition],
            applications: &[application; 2],
        },
        Table {
            partitions: &[partition],
            applications: &[Application {
                id: 2,
                partition: 1,
            }],
        },
        Table {
            partitions: &[Partition {
                id: 255,
                ..partition
            }],
            applications: &[],
        },
    ] {
        let mut bytes = [0xab; wire::EXTENDED];
        assert_eq!(
            Command::Partition(Vtcm::Set, entry).write(&mut bytes),
            Err(Error::Invalid(Invalid::Table))
        );
        assert_eq!(bytes, [0xab; wire::EXTENDED]);
    }
    let mut out = [0; wire::EXTENDED - 1];
    assert_eq!(
        Command::Partition(Vtcm::Set, table()).write(&mut out),
        Err(Error::Invalid(Invalid::Space))
    );
}
#[test]
fn dropped_exchange_and_backpressure() {
    let (s, mut c, mut p, mut host) = online();
    p.busy(2);
    c.begin(Command::Priority(Priority::AixMax)).unwrap();
    assert_eq!(c.step(&mut p, &s, &mut host), Ok(Event::Blocked));
    c.cancel().unwrap();
    assert_eq!(p.received.len(), 0);
    p.inject(Peer::Missing);
    assert!(
        s.run_within(
            us(50),
            c.execute(&mut p, &s, &mut host, Command::Activity(true))
        )
        .is_none()
    );
    assert!(c.cancel().is_err());
    assert!(!c.profile().active);
    assert!(c.stop(&s, &mut host).is_err());
    assert!(matches!(
        s.run(c.finish(&mut p, &s, &mut host)),
        Err(Error::Timeout {
            waiting_for: Wait::Command,
            ..
        })
    ));
    p.post(Message::Activity);
    s.run(c.finish(&mut p, &s, &mut host)).unwrap();
    assert_eq!(p.received.len(), 1);
    assert!(c.profile().active);
}
#[test]
fn negotiation_timeout_and_restart() {
    let s = world();
    let mut host = Host::default();
    let mut p = Model::new(ModelConfig {
        version: None,
        ..ModelConfig::default()
    });
    let mut c = Controller::new(
        Config {
            timeouts: fast(),
            ..config()
        },
        Profile::EMPTY,
    )
    .unwrap();
    let r = s.run_within(ms(2), c.start(&mut p, &s, &mut host)).unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Version,
            ..
        })
    ));
    p.post(Message::Version(3));
    s.run(c.finish(&mut p, &s, &mut host)).unwrap();
    c.begin(Command::Activity(true)).unwrap();
    p.post(Message::Version(2));
    assert_eq!(
        c.step(&mut p, &s, &mut host),
        Err(Error::Device(Fault::Restart))
    );
    assert_eq!(c.state(), State::Failed);
    c.reset(&s, &mut host).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn failed_host_cleanup_can_be_retried() {
    let (s, mut c, mut p, mut host) = online();
    p.post(Message::L3(80_000));
    c.step(&mut p, &s, &mut host).unwrap();
    host.fail = Some(Kind::Device);
    assert!(c.stop(&s, &mut host).is_err());
    assert_eq!(c.state(), State::Failed);
    c.reset(&s, &mut host).unwrap();
    assert_eq!(host.l3, [Some(80_000), None]);
}
#[test]
fn malformed_frame_and_recovery() {
    let (s, mut c, mut p, mut host) = online();
    p.inject(Peer::Short);
    assert_eq!(
        s.run(c.execute(&mut p, &s, &mut host, Command::Corner(Corner::Nominal))),
        Err(Error::Device(Fault::Wire))
    );
    assert_eq!(c.state(), State::Failed);
    c.reset(&s, &mut host).unwrap();
    p.post(Message::Version(2));
    s.run(c.start(&mut p, &s, &mut host)).unwrap();
    c.stop(&s, &mut host).unwrap();
}

#[test]
fn stale_limit_ack_is_never_sent_to_replacement_boot() {
    let s = world();
    let mut host = Host::default();
    let mut c = Controller::new(config(), profile()).unwrap();
    let mut old = ipc_model::Boot::new(Model::default(), u64::MAX);
    s.run(c.start(&mut old, &s, &mut host)).unwrap();
    old.port.post(Message::Limit(Corner::Turbo));
    assert_eq!(
        c.step(&mut old, &s, &mut host),
        Ok(Event::Limit(Corner::Turbo))
    );
    let mut new = ipc_model::Boot::new(Model::default(), 0);
    assert_eq!(s.run(c.finish(&mut new, &s, &mut host)), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.profile(), profile());
    assert_eq!(new.port.received.len(), 0);
    assert_eq!(host.limit, [Some(Corner::Turbo)]);
    c.reset(&s, &mut host).unwrap();
    assert_eq!(host.limit, [Some(Corner::Turbo), None]);
    s.run(c.start(&mut new, &s, &mut host)).unwrap();
    assert_eq!(new.port.received.len(), 6);
    assert_eq!(new.port.limit_ack, None);
    assert_eq!(new.port.corner, Corner::Nominal);
    assert_eq!(s.run(c.finish(&mut old, &s, &mut host)), Err(Error::Gone));
    c.reset(&s, &mut host).unwrap();
}
/// The setting of the SM8850, which its device tree leaves off.
#[test]
fn ending_processes_needs_version_three() {
    let s = world();
    let mut host = Host::default();
    let profile = Profile {
        kill: Some(false),
        ..Profile::EMPTY
    };
    let mut c = Controller::new(Config::LINUX, profile).unwrap();
    let mut start = |version, c: &mut Controller<'_>| {
        let mut p = Model::new(ModelConfig {
            version: Some(version),
            ..ModelConfig::default()
        });
        s.run_within(ms(2), c.start(&mut p, &s, &mut host))
            .unwrap()
            .unwrap();
        p
    };
    let old = start(2, &mut c);
    assert_eq!(old.received, Vec::<Vec<u8>>::new());
    assert_eq!(
        c.begin(Command::Kill(true)),
        Err(Error::Unsupported(Unsupported::Kill))
    );
    let mut host2 = Host::default();
    c.reset(&s, &mut host2).unwrap();
    let mut p = start(5, &mut c);
    assert_eq!(p.kill, Some(false));
    p.inject(Peer::Reject(7));
    let r = s
        .run_within(
            ms(2),
            c.execute(&mut p, &s, &mut host2, Command::Kill(true)),
        )
        .unwrap();
    assert_eq!(r, Err(Error::Device(Fault::Kill(7))));
    assert_eq!((c.profile().kill, p.kill), (Some(false), Some(false)));
    s.run_within(
        ms(2),
        c.execute(&mut p, &s, &mut host2, Command::Kill(true)),
    )
    .unwrap()
    .unwrap();
    assert_eq!((c.profile().kill, p.kill), (Some(true), Some(true)));
}
