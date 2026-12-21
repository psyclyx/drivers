//! Service discovery, stream ownership, delivery races and link faults.
mod common;
use common::{Memory, SENSOR, ignore};
use hw::{NopHal, time::ms};
use qcom_see::{
    Binary32, Command, Data, Error, Fault, Invalid, Notice, Outcome, Protocol, Rate, Request,
    State, Step, Suid, Wait,
    attribute::{Value, id},
    event::{self, Schema},
    request::{Lookup, Test},
};
use qcom_see_model::{Fault as Injection, Model, ModelConfig, Sensor};
use sim::{DMA_BASE, FlatRegs, Sim};
const QMI: Protocol = Protocol::Qmi { jumbo: true };
const DIRECT: [Protocol; 2] = [Protocol::Glink, Protocol::Ipc];
const OTHER: Suid = Suid { low: 21, high: 22 };
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn peer(protocol: Protocol, early: bool) -> Model {
    let mut remote = Model::new(ModelConfig {
        protocol,
        early,
        ..ModelConfig::default()
    });
    remote.register(Sensor::new(SENSOR, "accel")).unwrap();
    remote
}
fn stream() -> Request<'static> {
    Request::new(SENSOR, Command::Stream(Rate::millihertz(125_000).unwrap()))
}
fn on_change() -> Request<'static> {
    Request::new(SENSOR, Command::OnChange)
}
#[test]
fn handshake_version_and_ordered_release() {
    let s = sim();
    for protocol in [
        QMI,
        Protocol::Qmi { jumbo: false },
        Protocol::Ipc,
        Protocol::Glink,
    ] {
        let mut memory = Memory::new();
        let mut client = memory.attach(protocol);
        let mut remote = peer(protocol, false);
        assert_eq!(client.state(), State::Attached);
        assert!(client.begin(&s, stream()).is_err());
        s.run(client.start(&mut remote, &s, &mut ignore)).unwrap();
        assert_eq!(client.link().is_some(), protocol.direct());
        assert!(client.begin_start(&s).is_err());
        if protocol != Protocol::Glink {
            let version = s.run(client.version(&mut remote, &s, &mut ignore)).unwrap();
            assert_eq!(version.major, Some(1));
            assert_eq!(version.sensor_patch, Some(4));
        }
        let t = s
            .run(client.execute(&mut remote, &s, stream(), &mut ignore))
            .unwrap();
        assert_eq!(t.transaction.is_none(), protocol.direct());
        assert_eq!(client.client(), Some(remote.config().client));
        assert_eq!(remote.streams[0].rate.unwrap().scaled(1), Some(125));
        assert_eq!(client.subscription(SENSOR).unwrap().command(), Some(t.id));
        assert_eq!(client.begin_stop(&s), Err(Error::Invalid(Invalid::Busy)));
        s.run(client.execute(&mut remote, &s, on_change(), &mut ignore))
            .unwrap();
        assert_eq!(client.subscriptions().count(), 1);
        assert_eq!(remote.streams[0].rate, None);
        assert_eq!(remote.streams.len(), 1);
        s.run(client.shutdown(&mut remote, &s, &mut ignore))
            .unwrap();
        assert_eq!(remote.streams.len(), 0);
        assert_eq!(client.state(), State::Stopped);
        assert_eq!(client.client(), None);
        assert_eq!(remote.connected, !protocol.direct());
        assert!(client.advance(&mut remote, &s, &mut ignore).is_err());
        s.run(client.shutdown(&mut remote, &s, &mut ignore))
            .unwrap();
    }
}
#[test]
fn discovery_updates_and_nested_attributes() {
    let s = sim();
    let mut memory = Memory::new();
    let mut client = memory.attach(QMI);
    let mut remote = peer(QMI, true);
    s.run(client.start(&mut remote, &s, &mut ignore)).unwrap();
    let request = Request::new(
        Suid::DIRECTORY,
        Command::Lookup(Lookup {
            data_type: "accel",
            default_only: false,
            updates: true,
        }),
    );
    let mut found = Vec::new();
    let mut done = 0;
    let mut on_lookup = |notice: Notice<'_>| {
        let Notice::Event(e) = notice else { panic!() };
        match e.decode(Schema::Standard).unwrap() {
            Data::Lookup(l) => {
                assert_eq!(l.data_type, "accel");
                found.extend(l.sensors().map(Result::unwrap));
            }
            Data::Discovered => done += 1,
            _ => panic!(),
        }
    };
    s.run(client.execute(&mut remote, &s, request, &mut on_lookup))
        .unwrap();
    remote.register(Sensor::new(OTHER, "accel")).unwrap();
    assert_eq!(
        client.advance(&mut remote, &s, &mut on_lookup),
        Ok(Step::Received)
    );
    assert_eq!(done, 1);
    assert_eq!(found, [SENSOR, SENSOR, OTHER]);
    assert_eq!(remote.lookups.len(), 1);
    let mut parsed = false;
    s.run(client.execute(
        &mut remote,
        &s,
        Request::new(SENSOR, Command::Attributes),
        &mut |notice| {
            let Notice::Event(e) = notice else { panic!() };
            let Data::Attributes(attrs) = e.decode(Schema::Standard).unwrap() else {
                panic!()
            };
            assert_eq!(attrs.text(id::NAME), Ok(Some("accel")));
            assert_eq!(attrs.text(id::VENDOR), Ok(Some("Synthetic")));
            assert_eq!(
                attrs.find(id::AVAILABLE).unwrap().unwrap().scalar(),
                Ok(Value::Bool(true))
            );
            assert_eq!(
                attrs.find(id::HW_ID).unwrap().unwrap().scalar(),
                Ok(Value::Int(1001))
            );
            assert!(attrs.find(123).unwrap().is_none());
            let Value::Tuple(pair) = attrs.find(id::RANGES).unwrap().unwrap().scalar().unwrap()
            else {
                panic!()
            };
            assert!(pair.scalar().is_err());
            let ranges = pair
                .entries()
                .map(|v| match v.unwrap() {
                    Value::Float(n) => n.scaled(1).unwrap(),
                    _ => panic!(),
                })
                .collect::<Vec<_>>();
            assert_eq!(ranges, [-1, 1]);
            assert!(attrs.text(id::AVAILABLE).is_err());
            parsed = true;
        },
    ))
    .unwrap();
    assert!(parsed);
    s.run(client.shutdown(&mut remote, &s, &mut ignore))
        .unwrap();
    assert_eq!(remote.lookups.len(), 0);
}
#[test]
fn samples_and_flush_on_both_sides_of_ack() {
    let s = sim();
    for protocol in [QMI, Protocol::Glink] {
        for early in [false, true] {
            let mut memory = Memory::new();
            let mut client = memory.attach(protocol);
            let mut remote = peer(protocol, early);
            s.run(client.start(&mut remote, &s, &mut ignore)).unwrap();
            assert_eq!(
                s.run(client.flush(&mut remote, &s, SENSOR, &mut ignore)),
                Err(Error::Invalid(Invalid::Stream))
            );
            s.run(client.execute(&mut remote, &s, stream(), &mut ignore))
                .unwrap();
            assert!(
                remote
                    .sample(SENSOR, 52, &[Binary32::from_bits(0xbf80_0000)])
                    .unwrap()
            );
            let mut seen = Vec::new();
            s.run(client.flush(&mut remote, &s, SENSOR, &mut |notice| {
                let Notice::Event(e) = notice else { panic!() };
                if let Data::Sample(sample) = e.decode(Schema::Standard).unwrap() {
                    assert_eq!(e.timestamp, 52);
                    assert_eq!(sample.data.scaled::<1>(1000), Ok([-1000]));
                }
                seen.push(e.id);
            }))
            .unwrap();
            assert_eq!(seen, [event::SAMPLE, event::FLUSH]);
            assert!(!client.subscription(SENSOR).unwrap().flushing());
            remote.inject(Injection::FlushError(6));
            assert_eq!(
                s.run(client.flush(&mut remote, &s, SENSOR, &mut ignore)),
                Err(Error::Device(Fault::Rejected(6)))
            );
            remote.inject(Injection::Rejected(4));
            assert_eq!(
                s.run(client.flush(&mut remote, &s, SENSOR, &mut ignore)),
                Err(Error::Device(Fault::Rejected(4)))
            );
            assert!(!client.subscription(SENSOR).unwrap().flushing());
        }
    }
}
#[test]
fn missing_flush_resumed_after_late_marker() {
    let s = sim();
    let mut memory = Memory::new();
    let mut client = memory.attach(QMI);
    let mut remote = peer(QMI, false);
    client.begin_start(&s).unwrap();
    s.run(client.execute(&mut remote, &s, stream(), &mut ignore))
        .unwrap();
    remote.inject(Injection::MissingFlush);
    let r = s
        .run_within(ms(100), client.flush(&mut remote, &s, SENSOR, &mut ignore))
        .unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Flush,
            ..
        })
    ));
    assert!(client.subscription(SENSOR).unwrap().flushing());
    assert_eq!(
        client.begin(&s, stream()),
        Err(Error::Invalid(Invalid::Busy))
    );
    remote.events(SENSOR, &[(event::FLUSH, 4, &[])]).unwrap();
    s.run(client.wait_flushed(&mut remote, &s, SENSOR, &mut ignore))
        .unwrap();
    assert!(!client.subscription(SENSOR).unwrap().flushing());
}
#[test]
fn subscription_commit_only_on_acceptance() {
    let s = sim();
    let mut memory = Memory::new();
    let mut client = memory.attach(QMI);
    let mut remote = peer(QMI, false);
    client.begin_start(&s).unwrap();
    s.run(client.execute(&mut remote, &s, stream(), &mut ignore))
        .unwrap();
    let old = client.subscription(SENSOR);
    remote.inject(Injection::Rejected(7));
    assert_eq!(
        s.run(client.execute(&mut remote, &s, on_change(), &mut ignore)),
        Err(Error::Device(Fault::Rejected(7)))
    );
    assert_eq!(client.subscription(SENSOR), old);
    remote.inject(Injection::Service(94));
    assert_eq!(
        s.run(client.execute(
            &mut remote,
            &s,
            Request::new(SENSOR, Command::Disable),
            &mut ignore
        )),
        Err(Error::Device(Fault::Service(94)))
    );
    assert_eq!(client.subscription(SENSOR), old);
    assert!(
        s.run(client.execute(
            &mut remote,
            &s,
            Request::new(OTHER, Command::OnChange),
            &mut ignore
        ))
        .is_err()
    );
    assert_eq!(client.subscription(OTHER), None);
    remote.register(Sensor::new(OTHER, "gyro")).unwrap();
    s.run(client.execute(
        &mut remote,
        &s,
        Request::new(OTHER, Command::OnChange),
        &mut ignore,
    ))
    .unwrap();
    assert_eq!(client.subscriptions().count(), 2);
    let req = Request::new(Suid { low: 8, high: 9 }, Command::OnChange);
    assert_eq!(client.begin(&s, req), Err(Error::Invalid(Invalid::Storage)));
    s.run(client.shutdown(&mut remote, &s, &mut ignore))
        .unwrap();
    assert_eq!(remote.streams.len(), 0);
}
#[test]
fn debug_and_test_events() {
    let s = sim();
    let mut memory = Memory::new();
    let mut client = memory.attach(QMI);
    let mut remote = peer(QMI, true);
    client.begin_start(&s).unwrap();
    for command in [Command::Test(Test::Communication), Command::Debug] {
        let mut seen = false;
        s.run(
            client.execute(&mut remote, &s, Request::new(SENSOR, command), &mut |n| {
                let Notice::Event(e) = n else { panic!() };
                match e.decode(Schema::Standard).unwrap() {
                    Data::Tested(t) => {
                        assert!(t.passed);
                        assert_eq!(t.kind, 3);
                    }
                    Data::Debug(d) => assert_eq!(d.text, Some("running")),
                    _ => panic!(),
                }
                seen = true;
            }),
        )
        .unwrap();
        assert!(seen);
    }
}
#[test]
fn jumbo_encoding_and_size_limit() {
    let s = sim();
    let mut memory = Memory::new();
    let mut client = memory.attach(QMI);
    let mut remote = peer(QMI, false);
    client.begin_start(&s).unwrap();
    s.run(client.execute(&mut remote, &s, stream(), &mut ignore))
        .unwrap();
    remote.events(SENSOR, &[(777, 4, &[0x44; 1400])]).unwrap();
    let data = remote.queue.front().unwrap();
    assert!(Protocol::Qmi { jumbo: false }.parse(data).is_err());
    assert_eq!(qmi::Message::parse(data).unwrap().header.id, 0x22);
    let mut observed = 0;
    client
        .advance(&mut remote, &s, &mut |n| {
            if let Notice::Event(e) = n {
                observed = e.payload.len();
            }
        })
        .unwrap();
    assert_eq!(observed, 1400);
    assert!(remote.events(SENSOR, &[(777, 4, &[0; 10_240])]).is_err());
}
#[test]
fn transport_loss_and_bad_frames_require_reset() {
    let s = sim();
    for fault in [Injection::Malformed, Injection::Gone] {
        let mut memory = Memory::new();
        let mut client = memory.attach(QMI);
        let mut remote = peer(QMI, false);
        client.begin_start(&s).unwrap();
        remote.inject(fault);
        let err = s
            .run(client.execute(&mut remote, &s, stream(), &mut ignore))
            .unwrap_err();
        if fault == Injection::Gone {
            assert_eq!(err, Error::Gone);
        }
        assert_eq!(client.state(), State::Failed);
        assert!(client.begin_start(&s).is_err());
        client.after_reset(&s);
        assert_eq!(client.state(), State::Stopped);
        assert!(client.pending().is_none());
        client.begin_start(&s).unwrap();
    }
}
#[test]
fn blocked_sends_cancel_and_resume_pending() {
    let s = sim();
    let mut memory = Memory::new();
    let mut client = memory.attach(QMI);
    let mut remote = Model::new(ModelConfig {
        busy: 2,
        ..ModelConfig::default()
    });
    remote.register(Sensor::new(SENSOR, "gyro")).unwrap();
    client.begin_start(&s).unwrap();
    client.begin(&s, stream()).unwrap();
    assert_eq!(
        client.advance(&mut remote, &s, &mut ignore),
        Ok(Step::Blocked)
    );
    assert!(client.begin_version(&s).is_err());
    client.cancel_unsent(&s).unwrap();
    let t = client.begin(&s, stream()).unwrap();
    assert_eq!(
        client.advance(&mut remote, &s, &mut ignore),
        Ok(Step::Blocked)
    );
    assert_eq!(client.advance(&mut remote, &s, &mut ignore), Ok(Step::Sent));
    assert!(client.cancel_unsent(&s).is_err());
    let late = remote.queue.pop_front().unwrap();
    let mut stale = late.clone();
    stale[1] = stale[1].wrapping_sub(1);
    remote.queue.push_back(stale);
    let mut unmatched = 0;
    let r = s
        .run_within(
            ms(100),
            client.finish(&mut remote, &s, &mut |n| {
                if matches!(n, Notice::Unmatched(_)) {
                    unmatched += 1;
                }
            }),
        )
        .unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Exchange,
            ..
        })
    ));
    assert_eq!(unmatched, 1);
    assert_eq!(client.state(), State::Waiting);
    remote.queue.push_back(late);
    assert_eq!(
        s.run(client.finish(&mut remote, &s, &mut ignore)),
        Ok(Outcome::Accepted(t))
    );
}
#[test]
fn direct_limits_refusal_and_foreign_handles() {
    let s = sim();
    for protocol in DIRECT {
        let mut memory = Memory::new();
        let mut client = memory.attach(protocol);
        let mut denied = Model::new(ModelConfig {
            protocol,
            client: 0,
            ..ModelConfig::default()
        });
        assert_eq!(
            s.run(client.start(&mut denied, &s, &mut ignore)),
            Err(Error::Device(Fault::Refused))
        );
        let mut remote = Model::new(ModelConfig {
            protocol,
            limits: Some((6, 8)),
            ..ModelConfig::default()
        });
        s.run(client.start(&mut remote, &s, &mut ignore)).unwrap();
        if protocol == Protocol::Glink {
            assert_eq!(
                client.begin(&s, stream()),
                Err(Error::Invalid(Invalid::Length))
            );
            remote.events(SENSOR, &[(event::FLUSH, 4, &[])]).unwrap();
            assert!(matches!(
                client.advance(&mut remote, &s, &mut ignore),
                Err(Error::Device(Fault::Length(_)))
            ));
        } else {
            let mut other = Model::new(ModelConfig {
                protocol,
                client: 44,
                ..ModelConfig::default()
            });
            other.events(SENSOR, &[(event::FLUSH, 4, &[])]).unwrap();
            let mut foreign = false;
            client
                .advance(&mut other, &s, &mut |n| {
                    foreign = matches!(n, Notice::Foreign(_));
                })
                .unwrap();
            assert!(foreign);
            assert_eq!(client.client(), Some(remote.config().client));
        }
    }
}
#[test]
fn futures_are_send() {
    let mut memory = Memory::new();
    let mut client = memory.attach(QMI);
    let mut remote = peer(QMI, true);
    let h = NopHal;
    let mut ignore = ignore;
    {
        let f = client.start(&mut remote, &h, &mut ignore);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = client.version(&mut remote, &h, &mut ignore);
        hw::testing::assert_send(&f);
        println!("version {}", size_of_val(&f));
    }
    {
        let f = client.execute(&mut remote, &h, stream(), &mut ignore);
        hw::testing::assert_send(&f);
        println!("execute {}", size_of_val(&f));
    }
    {
        let f = client.flush(&mut remote, &h, SENSOR, &mut ignore);
        hw::testing::assert_send(&f);
        println!("flush {}", size_of_val(&f));
    }
    {
        let f = client.shutdown(&mut remote, &h, &mut ignore);
        hw::testing::assert_send(&f);
        println!("shutdown {}", size_of_val(&f));
    }
}

#[test]
fn gated_and_context_sources_share_normal_lifecycle() {
    let s = sim();
    let gate = Command::Gated(Rate::millihertz(20_000).unwrap());
    let detection = Command::HumanPresence(Binary32::from_scaled(1500, 1000));
    let hinge = Command::Hinge([3, 7]);
    for (kind, command) in [
        ("accel", gate),
        ("human_presence_detect", detection),
        ("hinge_angle", hinge),
    ] {
        let mut memory = Memory::new();
        let mut client = memory.attach(QMI);
        let mut remote = Model::new(ModelConfig::default());
        remote.register(Sensor::new(SENSOR, kind)).unwrap();
        s.run(client.start(&mut remote, &s, &mut ignore)).unwrap();
        s.run(client.execute(&mut remote, &s, Request::new(SENSOR, command), &mut ignore))
            .unwrap();
        assert_eq!(
            client.subscription(SENSOR).unwrap().command(),
            Some(command.id())
        );
        assert_eq!(remote.streams.len(), 1);
        if command == gate {
            assert_eq!(remote.streams[0].rate.unwrap().scaled(1000), Some(20_000));
            remote.events(SENSOR, &[(772, 100, &[])]).unwrap();
            let mut seen = false;
            let step = client
                .advance(&mut remote, &s, &mut |n| {
                    let Notice::Event(event) = n else { panic!() };
                    assert_eq!(event.decode(Schema::Gated), Ok(Data::Ungated));
                    seen = true;
                })
                .unwrap();
            assert_eq!(step, Step::Received);
            assert!(seen);
        }
        s.run(client.shutdown(&mut remote, &s, &mut ignore))
            .unwrap();
        assert_eq!(remote.streams.len(), 0);
    }
}
