//! Registered data types span interface generations, never sensor IDs.
mod common;
use common::{Memory, SENSOR, ignore};
use hw::{Bound, NopHal, time::ms};
use qcom_see::{
    Command, Error, Event, Fault, Notice, Protocol, Request, State, Step, Suid, Wait,
    directory::{Directory, Entry, Until},
    event,
    request::Lookup,
};
use qcom_see_model::{Fault as Injection, Model, ModelConfig, Sensor};
use sim::{DMA_BASE, FlatRegs, Sim};
const OTHER: Suid = Suid { low: 75, high: 101 };
const QMI: Protocol = Protocol::Qmi { jumbo: true };
const BOUND: Bound = Bound::new(ms(12), ms(1));
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn lookup(data_type: &str) -> Lookup<'_> {
    Lookup {
        data_type,
        updates: true,
        default_only: false,
    }
}
fn peer(protocol: Protocol, early: bool) -> Model {
    let mut m = Model::new(ModelConfig {
        protocol,
        early,
        ..Default::default()
    });
    m.register(Sensor::new(SENSOR, "gyro")).unwrap();
    m
}
#[test]
fn type_validation_precedes_io() {
    assert!(Directory::new(&mut []).is_err());
    for name in ["", "broken\0name", "gyro"] {
        let mut entries = [
            Entry::new(lookup(name), &mut []),
            Entry::new(lookup("gyro"), &mut []),
        ];
        assert!(Directory::new(&mut entries).is_err());
    }
}

#[test]
fn early_and_late_lists_include_absence_and_obey_boundaries() {
    let s = world();
    for protocol in [QMI, Protocol::Glink, Protocol::Ipc] {
        for early in [false, true] {
            let mut memory = Memory::new();
            let mut c = memory.attach(protocol);
            let mut p = peer(protocol, early);
            let mut storage = [Suid::DIRECTORY];
            let mut empty = [SENSOR];
            let mut rows = [
                Entry::new(lookup("gyro"), &mut storage),
                Entry::new(lookup("hinge_angle"), &mut empty),
            ];
            let mut d = Directory::new(&mut rows).unwrap();
            assert!(s.run(d.register(&mut c, &mut p, &s, &mut ignore)).is_err());
            s.run(c.start(&mut p, &s, &mut ignore)).unwrap();
            s.run(d.register(&mut c, &mut p, &s, &mut ignore)).unwrap();
            assert_eq!(d.accepted(&c), 2);
            assert_eq!(c.subscriptions().count(), 1);
            assert_eq!(d.ready(&c, Until::Lists), early);
            s.run(d.wait(&mut c, &mut p, &s, Until::Discovered, BOUND, &mut ignore))
                .unwrap();
            assert_eq!(d.discovery(&c), Some(2));
            assert_eq!(d.get(&c, "gyro").unwrap().ids, &[SENSOR]);
            let missing = d.get(&c, "hinge_angle").unwrap();
            assert_eq!(missing.ids.len(), 0);
            assert!(!missing.truncated());
            assert!(d.get(&c, "other").is_none());
            let before = p.sent.len();
            s.run(d.register(&mut c, &mut p, &s, &mut ignore)).unwrap();
            assert_eq!(p.sent.len(), before);
            s.run(c.execute(
                &mut p,
                &s,
                Request::new(Suid::DIRECTORY, Command::Disable),
                &mut ignore,
            ))
            .unwrap();
            assert_eq!(d.get(&c, "gyro"), None);
            assert_eq!(d.accepted(&c), 0);
            assert_eq!(c.discovery_time(), Some(2));
            s.run(d.register(&mut c, &mut p, &s, &mut ignore)).unwrap();
            s.run(d.wait(&mut c, &mut p, &s, Until::Discovered, BOUND, &mut ignore))
                .unwrap();
            s.run(c.shutdown(&mut p, &s, &mut ignore)).unwrap();
        }
    }
}

#[test]
fn replacement_updates_are_atomic_including_unretained_tail() {
    let s = world();
    let mut memory = Memory::new();
    let mut c = memory.attach(QMI);
    let mut p = peer(QMI, true);
    let mut storage = [Suid::DIRECTORY];
    let mut rows = [Entry::new(lookup("gyro"), &mut storage)];
    let mut d = Directory::new(&mut rows).unwrap();
    c.begin_start(&s).unwrap();
    s.run(d.register(&mut c, &mut p, &s, &mut ignore)).unwrap();
    p.register(Sensor::new(OTHER, "gyro")).unwrap();
    let track = |d: &mut Directory<'_, '_>, n: Notice<'_>| {
        if let Notice::Event(e) = n {
            assert!(d.observe(e).unwrap());
        }
    };
    assert_eq!(
        c.advance(&mut p, &s, &mut |n| track(&mut d, n)),
        Ok(Step::Received)
    );
    let both = d.get(&c, "gyro").unwrap();
    assert_eq!(both.ids, &[SENSOR]);
    assert_eq!(both.total, 2);
    assert!(both.truncated());
    let invalid = Event {
        suid: Suid::DIRECTORY,
        id: event::CONFIG,
        timestamp: 4,
        payload: &[
            10, 4, b'g', b'y', b'r', b'o', 18, 18, 9, 4, 0, 0, 0, 0, 0, 0, 0, 17, 3, 0, 0, 0, 0, 0,
            0, 0, 18, 0,
        ],
    };
    assert!(d.observe(invalid).is_err());
    let restored = d.get(&c, "gyro").unwrap();
    assert_eq!(restored.ids, &[SENSOR]);
    assert_eq!((restored.timestamp, restored.total), (1, 2));
    p.unregister(SENSOR).unwrap();
    c.advance(&mut p, &s, &mut |n| track(&mut d, n)).unwrap();
    let next = d.get(&c, "gyro").unwrap();
    assert_eq!(next.ids, &[OTHER]);
    assert!(!next.truncated());
    p.unregister(OTHER).unwrap();
    c.advance(&mut p, &s, &mut |n| track(&mut d, n)).unwrap();
    assert_eq!(d.get(&c, "gyro").unwrap().total, 0);
}

#[test]
fn discovery_is_independent_of_first_lists() {
    let s = world();
    let mut memory = Memory::new();
    let mut c = memory.attach(QMI);
    c.begin_start(&s).unwrap();
    let mut p = peer(QMI, false);
    p.defer_discovery = true;
    let mut rows = [Entry::new(lookup("gyro"), &mut [])];
    let mut d = Directory::new(&mut rows).unwrap();
    s.run(d.register(&mut c, &mut p, &s, &mut ignore)).unwrap();
    s.run(d.wait(&mut c, &mut p, &s, Until::Lists, BOUND, &mut ignore))
        .unwrap();
    assert!(d.get(&c, "gyro").unwrap().truncated());
    let outcome = s
        .run_within(
            ms(20),
            d.wait(&mut c, &mut p, &s, Until::Discovered, BOUND, &mut ignore),
        )
        .unwrap();
    assert!(matches!(
        outcome,
        Err(Error::Timeout {
            waiting_for: Wait::Discovery,
            ..
        })
    ));
    assert_eq!(d.discovery(&c), None);
    assert!(p.finish_discovery(1515).unwrap());
    assert!(!p.finish_discovery(1717).unwrap());
    s.run(d.wait(&mut c, &mut p, &s, Until::Discovered, BOUND, &mut ignore))
        .unwrap();
    assert_eq!(d.discovery(&c), Some(1515));
    assert_eq!(p.sent.len(), 1);
}

#[test]
fn registration_resumes_both_before_and_after_publication() {
    let s = world();
    let mut memory = Memory::new();
    let mut c = memory.attach(QMI);
    let mut p = Model::new(ModelConfig {
        busy: 8,
        early: true,
        ..Default::default()
    });
    p.register(Sensor::new(SENSOR, "gyro")).unwrap();
    let mut ids = [SENSOR];
    let mut rows = [Entry::new(lookup("gyro"), &mut ids)];
    let mut d = Directory::new(&mut rows).unwrap();
    c.begin_start(&s).unwrap();
    assert!(
        s.run_within(ms(2), d.register(&mut c, &mut p, &s, &mut ignore))
            .is_none()
    );
    assert_eq!(c.state(), State::Sending);
    d.cancel_unsent(&mut c, &s).unwrap();
    assert_eq!(c.state(), State::Running);
    p = peer(QMI, true);
    assert!(
        s.run_within(ms(1), d.register(&mut c, &mut p, &s, &mut ignore))
            .is_none()
    );
    assert_eq!(c.state(), State::Waiting);
    assert!(d.cancel_unsent(&mut c, &s).is_err());
    assert_eq!(d.get(&c, "gyro"), None);
    s.run(d.register(&mut c, &mut p, &s, &mut ignore)).unwrap();
    assert_eq!(d.get(&c, "gyro").unwrap().ids, &[SENSOR]);
    assert_eq!(p.sent.len(), 1);
}

#[test]
fn rejected_registration_does_not_publish_ids() {
    let s = world();
    let mut memory = Memory::new();
    let mut c = memory.attach(QMI);
    c.begin_start(&s).unwrap();
    let mut p = peer(QMI, true);
    p.inject(Injection::Rejected(5));
    let mut rows = [Entry::new(lookup("gyro"), &mut [])];
    let mut d = Directory::new(&mut rows).unwrap();
    assert_eq!(
        s.run(d.register(&mut c, &mut p, &s, &mut ignore)),
        Err(Error::Device(Fault::Rejected(5)))
    );
    assert_eq!(d.accepted(&c), 0);
    assert!(d.get(&c, "gyro").is_none());
    s.run(d.register(&mut c, &mut p, &s, &mut ignore)).unwrap();
    assert!(d.ready(&c, Until::Lists));
    assert_eq!(p.lookups.len(), 1);
}

#[test]
fn send() {
    let mut notify = ignore;
    let mut memory = Memory::new();
    let mut c = memory.attach(QMI);
    let mut p = peer(QMI, false);
    let mut ids = [SENSOR];
    let mut rows = [Entry::new(lookup("gyro"), &mut ids)];
    let mut d = Directory::new(&mut rows).unwrap();
    {
        let f = d.register(&mut c, &mut p, &NopHal, &mut notify);
        hw::testing::assert_send(&f);
        println!("directory register {}", size_of_val(&f));
    }
    let f = d.wait(&mut c, &mut p, &NopHal, Until::Lists, BOUND, &mut notify);
    hw::testing::assert_send(&f);
    println!("directory wait {}", size_of_val(&f));
}
