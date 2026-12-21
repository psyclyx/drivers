//! Dynamic discovery, streaming, ownership, backpressure and recovery.
mod common;
use common::Memory;
use flatbuffers::Table;
use google_usf::{
    ActivityState, Answer, Binary32, ClockPair, Command, Config, Controller, DisplayInfo,
    DisplayState, Error, Fault, Invalid, Mode, Notice, Result, Sampling, Script, Sensor, State,
    Step, Subscription, Timeouts, kind,
    registry::Property,
    uuid,
    wire::{self, Frame, Key, Reply},
};
use google_usf_model::{Descriptor, Model, ModelConfig, Row};
use hw::{Bound, NopHal, time::ms};
use sim::{DMA_BASE, FlatRegs, Sim};

const SENSOR: Sensor = Sensor {
    handle: 90,
    kind: kind::GYROSCOPE,
};
const CLIENT: u64 = 0x1234_5678_9988_7766;
const CFG: Sampling = Sampling::new(Mode::Continuous, CLIENT, 10_000_000);
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn peer() -> Model {
    let mut peer = Model::new(ModelConfig {
        maximum: 8192,
        ..ModelConfig::default()
    });
    peer.add(Descriptor::new(SENSOR.handle, SENSOR.kind, c"Rotation"));
    peer.directory.insert(uuid::SENSORS, 101);
    peer
}
fn ready(mem: &mut Memory) -> Controller<'_> {
    let mut ctrl = mem.attach(Config::LINUX);
    ctrl.start(&NopHal).unwrap();
    ctrl
}
fn run<'a>(
    s: &Sim<FlatRegs>,
    c: &'a mut Controller<'_>,
    hub: &mut Model,
    cmd: Command<'_>,
) -> Result<Answer<'a>> {
    s.run_within(ms(100), c.execute(hub, s, cmd, &mut |_| {}))
        .expect("request hung")
}
fn reporter(s: &Sim<FlatRegs>, c: &mut Controller<'_>, hub: &mut Model) -> Subscription {
    let Answer::Sampling(token) = run(s, c, hub, Command::Start(SENSOR, CFG)).unwrap() else {
        panic!()
    };
    token
}
#[test]
fn discover_and_control() {
    let s = sim();
    let mut hub = peer();
    let mut memory = Memory::new();
    let mut c = memory.attach(Config::LINUX);
    assert_eq!(c.state(), State::Attached);
    assert!(c.begin(&s, Command::Lookup(uuid::SENSORS)).is_err());
    c.start(&s).unwrap();
    assert!(c.start(&s).is_err());
    assert!(matches!(
        run(&s, &mut c, &mut hub, Command::Lookup([1; 16])),
        Err(Error::Device(Fault::Status(7)))
    ));
    let Answer::Server(directory) =
        run(&s, &mut c, &mut hub, Command::Lookup(uuid::SENSORS)).unwrap()
    else {
        panic!()
    };
    assert_eq!(directory, 101);
    let Answer::List(list) = run(&s, &mut c, &mut hub, Command::List(directory)).unwrap() else {
        panic!()
    };
    assert_eq!(
        list.handles().collect::<Result<Vec<_>>>(),
        Ok(vec![SENSOR.handle])
    );
    assert!(!list.is_empty());
    assert!(list.get(1).is_err());
    let handle = list.get(0).unwrap();
    let Answer::Info(info) = run(&s, &mut c, &mut hub, Command::Info(handle)).unwrap() else {
        panic!()
    };
    assert_eq!(info.sensor, SENSOR);
    assert_eq!(
        (info.name, info.vendor, info.path),
        (c"Rotation", c"Example", Some(c"/example"))
    );
    assert_eq!(info.range.scaled(1), Some(16));
    assert_eq!(info.resolution.scaled(1000), Some(125));
    assert_eq!(
        (info.reserved, info.capacity, info.minimum_ns, info.flag8),
        (3, 32, 1_000_000, true)
    );
    let token = reporter(&s, &mut c, &mut hub);
    assert_eq!(token.sensor(), SENSOR);
    assert_eq!(token.client(), CLIENT);
    assert_eq!(c.stop(&s), Err(Error::Invalid(Invalid::Busy)));
    let Answer::Active(state) = run(&s, &mut c, &mut hub, Command::Active(handle)).unwrap() else {
        panic!()
    };
    assert_eq!(state.state, ActivityState::Active);
    let cfg = Sampling {
        period_ns: 20_000_000,
        non_wake: true,
        ..CFG
    };
    let Answer::Sampling(next) = run(&s, &mut c, &mut hub, Command::Change(token, cfg)).unwrap()
    else {
        panic!()
    };
    assert_eq!(token.id(), next.id());
    assert_ne!(token, next);
    assert_eq!(
        c.begin(&s, Command::Stop(token)),
        Err(Error::Invalid(Invalid::Lease))
    );
    assert_eq!(hub.reporters[&next.id()].period, cfg.period_ns);
    assert!(hub.reporters[&next.id()].quiet);
    assert_eq!(c.subscriptions().collect::<Vec<_>>(), vec![next]);
    hub.status = Some(17);
    assert!(matches!(
        run(&s, &mut c, &mut hub, Command::Stop(next)),
        Err(Error::Device(Fault::Status(17)))
    ));
    assert_eq!(c.subscriptions().next(), Some(next));
    assert!(matches!(
        run(&s, &mut c, &mut hub, Command::Stop(next)),
        Ok(Answer::Ack)
    ));
    assert!(hub.reporters.is_empty());
    assert!(c.subscriptions().next().is_none());
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    c.start(&s).unwrap();
    assert!(c.begin(&s, Command::Stop(next)).is_err());
}
#[test]
fn samples_while_waiting_for_a_command() {
    let s = sim();
    let mut hub = peer();
    let mut memory = Memory::new();
    let mut c = ready(&mut memory);
    let token = reporter(&s, &mut c, &mut hub);
    let row = Row {
        stamp: 22,
        accuracy: 4,
        values: &[Binary32::from_scaled(-7, 8).unwrap(), Binary32::default()],
    };
    hub.samples(token.id(), &[row, row]).unwrap();
    let mut count = 0;
    let answer = s
        .run(
            c.execute(&mut hub, &s, Command::Echo(1, b"ping"), &mut |event| {
                let Notice::Samples(owner, matrix) = event else {
                    panic!()
                };
                assert_eq!(owner, Some(token));
                assert!(token.matches(matrix));
                for sample in matrix.samples() {
                    assert_eq!(sample.timestamp, 22);
                    assert_eq!(sample.value(0).and_then(|f| f.scaled(1000)), Some(-875));
                    count += 1;
                }
            }),
        )
        .unwrap();
    assert!(matches!(answer, Answer::Echo(b"ping")));
    assert_eq!(count, 2);
    assert_eq!(c.subscriptions().collect::<Vec<_>>(), [token]);
    assert_eq!(c.pending(), None);
}
#[test]
fn registry_loading_and_fragmented_echo() {
    let s = sim();
    let mut hub = peer();
    let mut memory = Memory::new();
    let mut c = memory.attach(Config {
        mtu: 192,
        ..Config::LINUX
    });
    hub.cfg.mtu = 192;
    c.start(&s).unwrap();
    let Answer::Server(h) = run(&s, &mut c, &mut hub, Command::Lookup(uuid::REGISTRY)).unwrap()
    else {
        panic!()
    };
    let Answer::Registry(props) = run(&s, &mut c, &mut hub, Command::Registry(h, c"/")).unwrap()
    else {
        panic!()
    };
    assert!(!props.loaded().unwrap());
    let script = Script {
        bytes: &[0x5a; 2049],
        cdt: 123,
        mlb: 456,
    };
    run(&s, &mut c, &mut hub, Command::Load(h, script)).unwrap();
    assert_eq!(hub.scripts, [(script.bytes.to_vec(), 123, 456)]);
    run(
        &s,
        &mut c,
        &mut hub,
        Command::Set(
            h,
            c"/",
            &[
                Property {
                    name: c"loaded",
                    value: c"1",
                },
                Property {
                    name: c"version",
                    value: c"2",
                },
            ],
        ),
    )
    .unwrap();
    let Answer::Registry(props) = run(&s, &mut c, &mut hub, Command::Registry(h, c"/")).unwrap()
    else {
        panic!()
    };
    assert!(props.loaded().unwrap());
    assert_eq!(props.len(), 2);
    assert_eq!(props.lookup(c"version"), Ok(Some(c"2")));
    let Answer::Echo(data) = run(&s, &mut c, &mut hub, Command::Echo(h, script.bytes)).unwrap()
    else {
        panic!()
    };
    assert_eq!(data, script.bytes);
    assert!(
        hub.delivered
            .iter()
            .filter(|packet| matches!(Frame::parse(packet), Ok(Frame::Fragment(_))))
            .count()
            > 10
    );
    assert_eq!(c.buffered(), 0);
    let expected = hub
        .requests
        .iter()
        .map(|message| {
            if message.len() > hub.cfg.mtu {
                message
                    .len()
                    .div_ceil(wire::Fragment::capacity(hub.cfg.mtu))
            } else {
                1
            }
        })
        .sum::<usize>();
    assert_eq!(hub.sent.len(), expected);
    assert_eq!(hub.requests.len(), 6);
}
#[test]
fn display_and_clocks() {
    let s = sim();
    let mut hub = peer();
    let mut memory = Memory::new();
    let mut c = ready(&mut memory);
    let time = hub.directory[&uuid::TIME];
    hub.clock = 9_999_000_001;
    assert!(matches!(
        run(&s, &mut c, &mut hub, Command::Time(time)),
        Ok(Answer::Time(9_999_000_001))
    ));
    let pair = ClockPair {
        host_ns: 123,
        hub_ns: 456,
    };
    run(&s, &mut c, &mut hub, Command::Sync(time, pair)).unwrap();
    assert_eq!(hub.sync, Some((123, 456)));
    let info = DisplayInfo {
        brightness: 471,
        state: DisplayState::Doze,
        display: 1,
        refresh_hz: 30,
        operation_hz: 120,
        leakage: Binary32::from_scaled(17, 10).unwrap(),
        luma: Binary32::from_scaled(74, 1).unwrap(),
        te2_hz: 60,
    };
    let h = hub.directory[&uuid::DISPLAY];
    run(&s, &mut c, &mut hub, Command::Display(h, info)).unwrap();
    let t = Table::root(hub.display.as_deref().unwrap()).unwrap();
    assert_eq!(t.get(0), Ok(Some(info.brightness)));
    assert_eq!(t.get(1), Ok(Some(2u8)));
    assert_eq!(t.get(2), Ok(Some(info.refresh_hz)));
    assert_eq!(t.get(3), Ok(Some(info.display)));
    assert_eq!(t.get(4), Ok(Some(info.leakage.to_bits())));
    assert_eq!(t.get(5), Ok(Some(info.luma.to_bits())));
    assert_eq!(t.get(6), Ok(Some(info.operation_hz)));
    assert_eq!(t.get(7), Ok(Some(info.te2_hz)));
}
#[test]
fn blocked_sends_cancellation_and_resume() {
    let s = sim();
    let mut hub = peer();
    let mut memory = Memory::new();
    let mut c = ready(&mut memory);
    hub.cfg.busy = 1;
    let command = Command::Echo(1, &[4; 2200]);
    let first = c.begin(&s, command).unwrap();
    assert_eq!(c.advance(&mut hub, &s, &mut |_| {}), Ok(Step::Blocked));
    assert_eq!(c.begin(&s, command), Err(Error::Invalid(Invalid::Busy)));
    c.cancel_unsent(&s).unwrap();
    let second = c.begin(&s, command).unwrap();
    assert_ne!(first, second);
    assert_eq!(c.advance(&mut hub, &s, &mut |_| {}), Ok(Step::Sent));
    assert_eq!(c.state(), State::Sending);
    assert_eq!(c.cancel_unsent(&s), Err(Error::Invalid(Invalid::Busy)));
    let result = s.run_within(ms(1), c.finish(&mut hub, &s, &mut |_| {}));
    assert!(result.is_none());
    assert_eq!(c.pending(), Some(second));
    let Answer::Echo(data) = s.run(c.finish(&mut hub, &s, &mut |_| {})).unwrap() else {
        panic!()
    };
    assert_eq!(data, &[4; 2200]);
    assert_eq!(hub.requests.len(), 1);
}
#[test]
fn timeout_retains_key_and_ignores_incorrect_correlations() {
    let s = sim();
    let mut hub = peer();
    let mut memory = Memory::new();
    let timeouts = Timeouts {
        transaction: Bound::new(ms(4), ms(1)),
    };
    let mut c = memory.attach(Config {
        timeouts,
        ..Config::LINUX
    });
    c.start(&s).unwrap();
    hub.silent = true;
    let cmd = Command::Extension {
        opcode: 200,
        server: 1,
        payload: Some(&[3, 2, 1]),
    };
    assert!(matches!(
        run(&s, &mut c, &mut hub, cmd),
        Err(Error::Timeout { .. })
    ));
    let key = c.pending().unwrap();
    assert_eq!(c.state(), State::Waiting);
    assert!(c.begin(&s, cmd).is_err());
    assert!(c.cancel_unsent(&s).is_err());
    hub.respond(Key { opcode: 80, ..key }, 0, None).unwrap();
    hub.respond(Key { request: 44, ..key }, 0, None).unwrap();
    hub.respond(key, 0, Some(b"ok")).unwrap();
    let mut stale = 0;
    let answer = s
        .run(c.finish(&mut hub, &s, &mut |event| {
            assert!(matches!(event, Notice::Unmatched(_)));
            stale += 1;
        }))
        .unwrap();
    assert!(matches!(answer, Answer::Extension(Some(b"ok"))));
    assert_eq!(stale, 2);
    assert_eq!(c.pending(), None);
    assert_eq!(hub.requests.len(), 1);
    assert_eq!(c.state(), State::Running);
}
#[test]
fn host_service_replies_do_not_replace_the_pending_key() {
    let s = sim();
    let mut hub = peer();
    let mut memory = Memory::new();
    let mut c = ready(&mut memory);
    let key = Key {
        opcode: 102,
        request: 8,
    };
    let mut buf = [0; 128];
    let call = wire::Call {
        key,
        server: 5,
        payload: Some(b"request"),
    };
    let n = call.encode(&mut buf).unwrap();
    hub.raw(&buf[..n]);
    let ask = c.begin(&s, Command::Lookup(uuid::TIME)).unwrap();
    assert_eq!(c.advance(&mut hub, &s, &mut |_| {}), Ok(Step::Sent));
    assert_eq!(
        c.advance(&mut hub, &s, &mut |event| {
            let Notice::Request(data) = event else {
                panic!()
            };
            assert_eq!(data, call);
        }),
        Ok(Step::Received)
    );
    hub.cfg.busy = 1;
    let reply = Reply {
        key,
        status: wire::UNSUPPORTED,
        payload: None,
    };
    assert_eq!(c.try_reply(&mut hub, &s, reply), Ok(false));
    assert_eq!(c.try_reply(&mut hub, &s, reply), Ok(true));
    assert_eq!(c.pending(), Some(ask));
    let Frame::Response(saved) = Frame::parse(&hub.replies[0]).unwrap() else {
        panic!()
    };
    assert_eq!(saved, reply);
    assert!(matches!(
        s.run(c.finish(&mut hub, &s, &mut |_| {})),
        Ok(Answer::Server(_))
    ));
}
#[test]
fn slot_limits_and_generation_after_reset() {
    let s = sim();
    let mut hub = peer();
    let mut memory = Memory::new();
    let mut c = ready(&mut memory);
    let original = reporter(&s, &mut c, &mut hub);
    let _two = reporter(&s, &mut c, &mut hub);
    let _three = reporter(&s, &mut c, &mut hub);
    assert_eq!(
        c.begin(&s, Command::Start(SENSOR, CFG)),
        Err(Error::Invalid(Invalid::Full))
    );
    c.after_reset(&s);
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.subscriptions().count(), 0);
    c.start(&s).unwrap();
    hub = peer();
    let replacement = reporter(&s, &mut c, &mut hub);
    assert_eq!(replacement.id(), original.id());
    assert_ne!(replacement, original);
    assert_eq!(
        c.begin(&s, Command::Stop(original)),
        Err(Error::Invalid(Invalid::Lease))
    );
}
#[test]
fn malformed_start_success_and_transport_failure_require_reset() {
    let s = sim();
    let mut hub = peer();
    let mut memory = Memory::new();
    let mut c = ready(&mut memory);
    hub.silent = true;
    let key = c.begin(&s, Command::Start(SENSOR, CFG)).unwrap();
    hub.respond(key, 0, None).unwrap();
    assert!(matches!(
        s.run(c.finish(&mut hub, &s, &mut |_| {})),
        Err(Error::Device(Fault::Sampling))
    ));
    assert_eq!(c.state(), State::Failed);
    assert!(c.start(&s).is_err());
    assert!(c.advance(&mut hub, &s, &mut |_| {}).is_err());
    c.after_reset(&s);
    c.start(&s).unwrap();
    hub.vanish_at(hub.accesses + 1);
    assert!(matches!(
        run(&s, &mut c, &mut hub, Command::Time(1)),
        Err(Error::Gone)
    ));
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn capacity_is_checked_before_publication() {
    let s = sim();
    let mut hub = peer();
    let mut memory = Memory::new();
    assert!(
        Controller::new(
            Config {
                mtu: 71,
                ..Config::LINUX
            },
            1,
            memory.buffers()
        )
        .is_err()
    );
    assert!(
        Controller::new(
            Config {
                budget: 0,
                ..Config::LINUX
            },
            1,
            memory.buffers()
        )
        .is_err()
    );
    let mut small = memory.buffers();
    small.reply = &mut [];
    let mut c = Controller::new(Config::LINUX, 2, small).unwrap();
    c.start(&s).unwrap();
    assert!(c.begin(&s, Command::Echo(1, &[0; 4096])).is_err());
    assert_eq!(c.state(), State::Running);
    assert_eq!(hub.accesses, 0);
    assert!(matches!(
        run(&s, &mut c, &mut hub, Command::Echo(1, b"overflow")),
        Err(Error::Device(Fault::Length(_)))
    ));
    assert_eq!(c.state(), State::Running);
}
#[test]
fn send_and_sizes() {
    let mut hub = ipc_model::Queue::new(4, 1024);
    let mut memory = Memory::new();
    let mut c = ready(&mut memory);
    let mut notices = |_: Notice<'_>| {};
    {
        let f = c.execute(&mut hub, &NopHal, Command::Start(SENSOR, CFG), &mut notices);
        hw::testing::assert_send(&f);
        println!("execute {}", size_of_val(&f));
    }
    {
        let f = c.finish(&mut hub, &NopHal, &mut notices);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
}
