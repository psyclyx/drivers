//! End-to-end setting, region, batch, movement, and raw sensor tests.
mod common;
use common::{active, ignore, ready, session};
use qcom_loc::{Error, Event, Fault, State, Step};
use qmi::{
    loc::{self, assist, batch, event, fence, gnss, inertial},
    packed::Sequence,
    radio::Empty,
};

#[test]
fn session_settings_round_trip() {
    let (s, mut c, mut p) = active();
    macro_rules! run {
        ($op:ident,$arg:expr) => {
            s.run(c.execute(&mut p, &s, loc::$op, $arg, &mut ignore))
                .unwrap()
        };
    }
    let info = run!(GetCriteria, Empty);
    assert_eq!(info.share, Some(false));
    assert_eq!(
        run!(GetEvents, Empty).mask,
        Some(common::subscription().mask)
    );
    run!(Inform, loc::Word { value: 2 });
    run!(SetLowPower, loc::Switch { enabled: true });
    assert_eq!(run!(GetLowPower, Empty).enabled, Some(true));
    run!(SetSbas, loc::Switch { enabled: true });
    assert_eq!(run!(GetSbas, Empty).enabled, Some(true));
    run!(SetExternalPower, loc::Word { value: 2 });
    assert_eq!(run!(GetExternalPower, Empty).value, Some(2));
    run!(SetLock, loc::Word { value: 4 });
    assert_eq!(run!(GetLock, Empty).value, Some(4));
    run!(SetNmea, loc::Word { value: 3 });
    assert_eq!(run!(GetNmea, Empty).value, Some(3));
    run!(SetXtraTime, loc::Switch { enabled: true });
    assert_eq!(run!(GetXtraTime, Empty).enabled, Some(true));
    run!(XtraVersion, loc::Word { value: 3 });
    assert_eq!(p.peer.service.version, 3);
    assert!(run!(Validity, Empty).window.is_none());
}
#[test]
fn aided_engine_settings() {
    let (s, mut c, mut p) = ready();
    macro_rules! run {
        ($op:ident,$arg:expr) => {
            s.run(c.execute(&mut p, &s, loc::$op, $arg, &mut ignore))
                .unwrap()
        };
    }
    run!(
        SetEngine,
        assist::Engine {
            injection: Some(true),
            store: Some(false),
            ..Default::default()
        }
    );
    let engine = run!(GetEngine, assist::EngineQuery { mask: 5 });
    assert_eq!(engine.injection, Some(true));
    assert_eq!(engine.store, Some(false));
    run!(
        SetProtocol,
        assist::Protocol {
            supl: Some(3),
            supl_security: Some(true),
            ..Default::default()
        }
    );
    let protocol = run!(GetProtocol, loc::Mask { mask: 5 });
    assert_eq!(protocol.supl, Some(3));
    assert_eq!(protocol.supl_security, Some(true));
    run!(
        InjectLocalTime,
        assist::LocalTime {
            millis: 2000,
            zone: assist::Zone { dst: 0, raw: 3600 }
        }
    );
    assert_eq!(p.peer.service.zone.unwrap().raw, 3600);
    run!(
        Delete,
        assist::Delete {
            all: true,
            satellites: None,
            gnss: None,
            cells: None,
            clock: None,
            beidou: None,
            galileo: None
        }
    );
    run!(
        DeleteGnss,
        assist::DeleteService {
            all: false,
            clock: Some(7),
            cells: None,
            common: None,
            satellites: None
        }
    );
}
#[test]
fn inertial_bursts_and_time_reference() {
    let (s, mut c, mut p) = ready();
    macro_rules! run {
        ($op:ident,$arg:expr) => {
            s.run(c.execute(&mut p, &s, loc::$op, $arg, &mut ignore))
                .unwrap()
        };
    }
    run!(
        SetSensors,
        inertial::Options {
            usage: Some(1),
            provider: Some(2)
        }
    );
    assert_eq!(run!(GetSensors, Empty).provider, Some(2));
    run!(
        Sync,
        inertial::Sync {
            counter: 44,
            received: 12,
            sent: 14
        }
    );
    assert_eq!(p.peer.service.reference, Some(44));
    run!(
        SetStationary,
        inertial::Stationary {
            stationary: true,
            confidence: Some(88)
        }
    );
    run!(
        Motion,
        inertial::Movement {
            motion: inertial::Motion {
                state: 1,
                ..Default::default()
            }
        }
    );
    run!(
        Steps,
        inertial::Steps {
            count: 19,
            ..Default::default()
        }
    );
    assert_eq!(p.peer.service.steps, 19);
    let sample = [inertial::Sample::default(); 51];
    let vector = |n| inertial::Vector {
        first: 3,
        flags: 1,
        samples: Sequence::new(&sample[..n]),
    };
    let mut input = inertial::Sensors {
        token: Some(11),
        acceleration: Some(vector(51)),
        ..Default::default()
    };
    assert!(c.begin(&s, loc::InjectSensors, input).is_err());
    input.acceleration = Some(vector(50));
    input.rotation = Some(vector(10));
    let ack = run!(InjectSensors, input);
    assert_eq!(ack.acceleration, Some(50));
    assert_eq!(ack.rotation, Some(10));
}
#[test]
fn reserve_collect_stop_read_release() {
    let (s, mut c, mut p) = ready();
    macro_rules! run {
        ($op:ident,$arg:expr) => {
            s.run(c.execute(&mut p, &s, loc::$op, $arg, &mut ignore))
                .unwrap()
        };
    }
    let opts = batch::Options {
        request: Some(6),
        period: Some(500),
        ..Default::default()
    };
    assert!(c.begin(&s, loc::StartBatch, opts).is_err());
    run!(
        Register,
        loc::Registration {
            mask: event::FULL | event::LIVE | event::BATCH,
            ..Default::default()
        }
    );
    p.peer.service.available = 3;
    let reserve = run!(
        Reserve,
        batch::Capacity {
            token: 31,
            count: 5
        }
    );
    assert_eq!(reserve.count, 3);
    assert_eq!(c.device().batch().capacity, 3);
    run!(StartBatch, opts);
    assert_eq!(c.state(), State::Running);
    assert!(c.begin(&s, loc::Release, loc::Word { value: 32 }).is_err());
    for fix in 1..=3 {
        p.peer.service.records.push_back(batch::Record {
            fix,
            ..Default::default()
        });
    }
    p.post(loc::Full, batch::Filled { count: 3 }).unwrap();
    c.step(&mut p, &s, &mut |e| assert!(matches!(e, Event::Full(3))))
        .unwrap();
    assert!(c.device().batch().full);
    assert!(
        c.begin(
            &s,
            loc::StopBatch,
            batch::Halt {
                token: 33,
                request: None
            }
        )
        .is_err()
    );
    run!(
        StopBatch,
        batch::Halt {
            token: 33,
            request: Some(6)
        }
    );
    assert_eq!(c.state(), State::Registered);
    assert!(c.stop(&s).is_err());
    assert!(
        c.begin(
            &s,
            loc::ReadBatch,
            batch::Read {
                count: 6,
                token: 90
            }
        )
        .is_err()
    );
    let records = run!(
        ReadBatch,
        batch::Read {
            count: 2,
            token: 34
        }
    );
    assert_eq!(
        records
            .records
            .unwrap()
            .iter()
            .map(|r| r.fix)
            .collect::<Vec<_>>(),
        [1, 2]
    );
    assert!(!c.device().batch().full);
    assert_eq!(
        run!(
            ReadBatch,
            batch::Read {
                count: 2,
                token: 35
            }
        )
        .count,
        Some(1)
    );
    run!(Release, loc::Word { value: 36 });
    assert_eq!(c.device().batch().capacity, 0);
    c.stop(&s).unwrap();
}
#[test]
fn inconsistent_batch_count_fails_safely() {
    let (s, mut c, mut p) = ready();
    let entry = batch::Capacity {
        count: 3,
        token: 20,
    };
    s.run(c.execute(&mut p, &s, loc::Reserve, entry, &mut ignore))
        .unwrap();
    let read = batch::Read {
        token: 22,
        count: 1,
    };
    p.post(
        loc::Done(loc::ReadBatch),
        batch::Records {
            status: 0,
            token: 22,
            count: Some(1),
            records: None,
        },
    )
    .unwrap();
    let got = s.run(c.execute(&mut p, &s, loc::ReadBatch, read, &mut ignore));
    assert!(matches!(got, Err(Error::Device(Fault::Protocol))));
    assert_eq!(c.state(), State::Uncertain);
}
#[test]
fn circular_region_lifetime() {
    let (s, mut c, mut p) = ready();
    macro_rules! run {
        ($op:ident,$arg:expr) => {
            s.run(c.execute(&mut p, &s, loc::$op, $arg, &mut ignore))
                .unwrap()
        };
    }
    let mut add = fence::Add {
        token: 5,
        breaches: 3,
        include: false,
        ..Default::default()
    };
    assert!(c.begin(&s, loc::AddFence, add).is_err());
    add.area.radius = 150;
    let id = run!(AddFence, add).id.unwrap();
    let edit = fence::Update {
        id,
        token: 7,
        state: Some(2),
        breaches: None,
        responsiveness: None,
    };
    run!(EditFence, edit);
    let info = run!(QueryFence, fence::Region { id, token: 8 });
    assert_eq!(info.state, Some(2));
    assert_eq!(info.area.unwrap().radius, 150);
    let region = fence::Region { id, token: 9 };
    run!(DeleteFence, region);
    let result = s.run(c.execute(&mut p, &s, loc::DeleteFence, region, &mut ignore));
    assert!(matches!(result, Err(Error::Device(Fault::Completion(3)))));
}
#[test]
fn distance_and_periodic_fixes_can_overlap() {
    let (s, mut c, mut p) = active();
    let request = batch::Distance {
        request: 1,
        distance: 45,
        kind: 1,
        origin: false,
        latency: None,
        usage: Some(1),
    };
    s.run(c.execute(&mut p, &s, loc::StartDistance, request, &mut ignore))
        .unwrap();
    assert_eq!(c.device().distance(), Some(1));
    assert!(c.begin(&s, loc::StartDistance, request).is_err());
    p.post(
        loc::Travel,
        batch::Travel {
            request: 1,
            ..Default::default()
        },
    )
    .unwrap();
    c.step(&mut p, &s, &mut |event| {
        assert!(matches!(event, Event::Travel(_)));
    })
    .unwrap();
    assert!(
        c.begin(&s, loc::StopDistance, batch::Id { request: 4 })
            .is_err()
    );
    s.run(c.execute(
        &mut p,
        &s,
        loc::StopDistance,
        batch::Id { request: 1 },
        &mut ignore,
    ))
    .unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.device().session().unwrap().id, session().session);
}
#[test]
fn observations_and_polynomial_subscription() {
    let (s, mut c, mut p) = ready();
    let mask = event::OBSERVATIONS | event::POLYNOMIALS;
    s.run(c.execute(
        &mut p,
        &s,
        loc::Register,
        loc::Registration {
            mask,
            ..Default::default()
        },
        &mut ignore,
    ))
    .unwrap();
    let constellation = gnss::Constellations {
        observations: Some(31),
        polynomials: Some(31),
    };
    s.run(c.execute(&mut p, &s, loc::Constellations, constellation, &mut ignore))
        .unwrap();
    let values = [
        gnss::Measurement {
            id: 1,
            status: 1 << 55,
            ..Default::default()
        },
        gnss::Measurement {
            id: 2,
            ..Default::default()
        },
    ];
    let epoch = gnss::Epoch {
        sequence: 1,
        total: 1,
        system: 1,
        measurements: Some(Sequence::new(&values)),
        ..Default::default()
    };
    p.post(loc::Measurements, epoch).unwrap();
    p.post(
        loc::Polynomial,
        gnss::Polynomial {
            id: 2,
            ..Default::default()
        },
    )
    .unwrap();
    let mut ids = Vec::new();
    for _ in 0..2 {
        let step = c
            .step(&mut p, &s, &mut |event| match event {
                Event::Observations(data) => ids.extend(
                    data.measurements
                        .unwrap()
                        .iter()
                        .filter(|v| !v.excluded())
                        .map(|v| v.id),
                ),
                Event::Polynomial(data) => ids.push(data.id),
                _ => panic!("unexpected event"),
            })
            .unwrap();
        assert_eq!(step, Step::Notice);
    }
    assert_eq!(ids, [2, 2]);
}
