//! Threshold conversions, asynchronous sequencing and reconnects.
mod common;
use common::{CONFIG, SAMPLE, TRIPS, client, cooling, ignore, millidegrees, sensors, world};
use hw::{Kind, NopHal, time::us};
use ipc::Packet;
use ipc_model::Queue;
use proptest::prelude::*;
use qcom_qmi_thermal::{
    Action, Cause, Command, Config, Controller, Device, Error, Event, Fault, Invalid, Limits, Name,
    Notice, Outcome, Profile, Reading, Service, State, Trip, Wait,
};
use qcom_qmi_thermal_model::{Fault as Remote, Model, ModelConfig, level, sample};
use qmi::{Status, thermal::sensor};
#[test]
fn discover_all_names() {
    let s = world();
    let mut m = Model::default();
    for i in 0..96 {
        m.sensor(format!("T{i}").as_bytes(), SAMPLE);
    }
    let mut d = [Device::EMPTY; 96];
    let mut c = client(&mut d, Service::Sensor);
    m.inject(Remote::Stale);
    assert_eq!(s.run(c.start(&mut m, &s)), Ok(96));
    assert_eq!(c.find(b"t94"), Some(94));
    assert_eq!(c.devices()[32].name.bytes(), b"T32");
    assert_eq!(
        c.begin(&s, Command::List),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(
        c.begin(&s, Command::Read(96)),
        Err(Error::Invalid(Invalid::Device))
    );
    c.stop(&s).unwrap();
    assert_eq!(c.devices().len(), 0);
}
#[test]
fn version_two_lists_pages_and_has_millidegrees() {
    let s = world();
    let mut m = millidegrees();
    for i in 2..97 {
        m.sensor(format!("T{i}").as_bytes(), (-2501i32).cast_unsigned());
    }
    let mut devices = [Device::EMPTY; 97];
    let mut c = client(&mut devices, Service::SensorV2);
    assert_eq!(s.run(c.start(&mut m, &s)), Ok(97));
    let ids = m.history.iter().map(|h| h.id).collect::<Vec<_>>();
    assert_eq!(ids, [0x30, 0x31, 0x31]);
    assert_eq!(c.find(b"t96"), Some(96));
    let out = s.run(c.execute(&mut m, &s, Command::Read(96), &mut ignore));
    let sample = Reading {
        milli_celsius: -2501,
        cause: Cause::Current,
        sequence: Some(1),
    };
    assert_eq!(out, Ok(Outcome::Temperature(sample)));
    let limits = Limits {
        low: Some(-10_001),
        high: Some(40_001),
    };
    s.run(c.execute(&mut m, &s, Command::Trip(96, limits), &mut ignore))
        .unwrap();
    assert_eq!(m.devices[96].high, Some(40_001));
    assert_eq!(m.devices[96].low, Some((-10_001i32).cast_unsigned()));
    m.temperature(96, 41_000);
    let mut seen = Vec::new();
    c.step(&mut m, &s, &mut |n| seen.push(n)).unwrap();
    let crossed = Reading {
        milli_celsius: 41_000,
        cause: Cause::High,
        sequence: None,
    };
    assert_eq!(seen, [Notice::Temperature(96, crossed, Some(Trip::High))]);
    s.run(c.release(&mut m, &s, &mut ignore)).unwrap();
    c.stop(&s).unwrap();
}
/// A peer that takes most of the time allowed for each reply.
struct Slow(Model, u32);
impl Packet for Slow {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.1 = 40;
        self.0.try_send(bytes)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        if self.1 > 0 {
            self.1 -= 1;
            return Ok(None);
        }
        self.0.try_recv(dst)
    }
}
#[test]
fn each_page_has_the_whole_timeout() {
    let s = world();
    let mut devices = [Device::EMPTY; 2];
    let mut c = client(&mut devices, Service::SensorV2);
    let mut p = Slow(millidegrees(), 0);
    let start = s.now();
    assert_eq!(s.run(c.start(&mut p, &s)), Ok(2));
    assert!(s.now().since(start) > CONFIG.timeout.limit);
}
#[test]
fn version_two_without_room_or_sensors() {
    for (n, room, want) in [
        (0, 1, Ok(0)),
        (1, 1, Ok(1)),
        (2, 1, Err(Error::Invalid(Invalid::Storage))),
    ] {
        let s = world();
        let mut m = Model::new(ModelConfig {
            service: Service::SensorV2,
            ..ModelConfig::default()
        });
        for i in 0..n {
            m.sensor(&[b'a' + i], 0);
        }
        let mut d = [Device::EMPTY; 1];
        let mut c = client(&mut d[..room], Service::SensorV2);
        assert_eq!(s.run(c.start(&mut m, &s)), want);
    }
}
#[test]
fn coolers_in_the_extension() {
    let s = world();
    let mut m = Model::new(ModelConfig {
        service: Service::Cooling,
        ..ModelConfig::default()
    });
    for i in 0..96 {
        m.cooler(format!("c{i}").as_bytes(), 3);
    }
    let mut d = [Device::EMPTY; 96];
    let rx = [0; qmi::thermal::cooling::MAX_EXTENDED];
    let mut c = Controller::new(Service::Cooling, rx, &mut d, CONFIG).unwrap();
    assert_eq!(s.run(c.start(&mut m, &s)), Ok(96));
    s.run(c.execute(&mut m, &s, Command::Cool(95, Action::Set(2)), &mut ignore))
        .unwrap();
    assert_eq!(m.devices[95].vote, 2);
}
#[test]
fn invalid_or_missing_inventory() {
    for i in 0..4 {
        let s = world();
        let mut m = sensors();
        match i {
            0 => m.inject(Remote::Short),
            1 => m.inject(Remote::NoList),
            2 => m.sensor(b"aA", 0),
            _ => {}
        }
        let mut d = [Device::EMPTY; 3];
        let mut c = client(&mut d[..if i == 3 { 1 } else { 3 }], Service::Sensor);
        assert!(s.run(c.start(&mut m, &s)).is_err());
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.devices().len(), 0);
        c.disconnect(&s);
        assert_eq!(c.state(), State::Stopped);
    }
}
#[test]
fn both_report_orders() {
    for first in [false, true] {
        let s = world();
        let mut m = Model::new(ModelConfig {
            indication_first: first,
            ..ModelConfig::default()
        });
        m.sensor(b"aa", SAMPLE);
        let mut d = [Device::EMPTY; 1];
        let mut c = client(&mut d, Service::Sensor);
        s.run(c.start(&mut m, &s)).unwrap();
        let mut reports = Vec::new();
        for seq in 1..=2 {
            let result = s
                .run(c.execute(&mut m, &s, Command::Read(0), &mut |n| reports.push(n)))
                .unwrap();
            let sample = Reading {
                cause: Cause::Current,
                milli_celsius: 20250,
                sequence: Some(seq),
            };
            assert_eq!(result, Outcome::Temperature(sample));
            assert_eq!(c.devices()[0].thermal.unwrap().reading, Some(sample));
            assert_eq!(reports.last(), Some(&Notice::Temperature(0, sample, None)));
        }
        assert_eq!(reports.len(), 2);
    }
}
#[test]
fn service_without_sequences() {
    let s = world();
    let mut m = Model::new(ModelConfig {
        echo: false,
        ..ModelConfig::default()
    });
    m.sensor(b"bb", 0xc020_0000);
    let mut d = [Device::EMPTY; 1];
    let mut c = Controller::new(
        Service::Sensor,
        [0; sensor::MAX_RECEIVE],
        &mut d,
        Config::LINUX,
    )
    .unwrap();
    s.run(c.start(&mut m, &s)).unwrap();
    let out = s
        .run(c.execute(&mut m, &s, Command::Read(0), &mut ignore))
        .unwrap();
    assert_eq!(
        out,
        Outcome::Temperature(Reading {
            milli_celsius: -2500,
            cause: Cause::Current,
            sequence: None
        })
    );
}
#[test]
fn issued_sample_cannot_be_replaced_by_stale_data() {
    let s = world();
    let mut m = sensors();
    let mut d = [Device::EMPTY; 2];
    let mut c = client(&mut d, Service::Sensor);
    s.run(c.start(&mut m, &s)).unwrap();
    c.begin(&s, Command::Read(0)).unwrap();
    m.busy = 1;
    m.queue
        .push_back(sample(b"aa", Cause::Current, Some(0), Some(1)));
    c.step(&mut m, &s, &mut ignore).unwrap();
    assert_eq!(c.devices()[0].thermal.unwrap().reading, None);
    m.inject(Remote::WrongSequence);
    m.queue
        .push_back(sample(b"bb", Cause::Current, Some(0), Some(1)));
    let out = s.run(c.finish(&mut m, &s, &mut ignore));
    assert!(matches!(
        out,
        Err(Error::Timeout {
            waiting_for: Wait::Exchange,
            ..
        })
    ));
    assert_eq!(c.pending(), Some(Command::Read(0)));
    assert_eq!(c.devices()[0].thermal.unwrap().reading, None);
    assert_eq!(c.devices()[1].thermal.unwrap().reading, None);
    m.queue
        .push_back(sample(b"aA", Cause::Current, Some(SAMPLE), Some(1)));
    assert!(matches!(
        s.run(c.finish(&mut m, &s, &mut ignore)),
        Ok(Outcome::Temperature(_))
    ));
    assert_eq!(m.history.len(), 2);
}
#[test]
fn thresholds_and_release() {
    let s = world();
    let mut m = sensors();
    let mut d = [Device::EMPTY; 2];
    let mut c = client(&mut d, Service::Sensor);
    s.run(c.start(&mut m, &s)).unwrap();
    s.run(c.execute(&mut m, &s, Command::Trip(0, TRIPS), &mut ignore))
        .unwrap();
    assert_eq!(m.devices[0].low, Some(0xc020_0000));
    assert_eq!(m.devices[0].high, Some(0x4220_0000));
    let mut observed = Vec::new();
    for bits in [0x4220_0000, 0x4230_0000, 0xc020_0000] {
        m.temperature(0, bits);
        c.step(&mut m, &s, &mut |n| {
            if let Notice::Temperature(_, r, trip) = n {
                observed.push((r.milli_celsius, trip));
            }
        })
        .unwrap();
    }
    assert_eq!(
        observed,
        [(40000, Some(Trip::High)), (-2500, Some(Trip::Low))]
    );
    assert!(c.stop(&s).is_err());
    s.run(c.release(&mut m, &s, &mut ignore)).unwrap();
    assert_eq!(m.devices[0].high, None);
    assert_eq!(m.devices[0].low, None);
    c.stop(&s).unwrap();
}
#[test]
fn invalid_trips_and_malformed_samples() {
    for value in [
        None,
        Some(0x7f80_0000),
        Some(0x7fc0_0001),
        Some(0x7f7f_ffff),
    ] {
        let s = world();
        let mut m = sensors();
        let mut d = [Device::EMPTY; 2];
        let mut c = client(&mut d, Service::Sensor);
        s.run(c.start(&mut m, &s)).unwrap();
        for low in [40000, 40001, i32::MIN] {
            let limits = Limits {
                low: Some(low),
                ..TRIPS
            };
            assert_eq!(
                c.begin(&s, Command::Trip(0, limits)),
                Err(Error::Invalid(Invalid::Limits))
            );
        }
        m.queue.push_back(sample(b"aa", Cause::High, value, None));
        assert_eq!(
            c.step(&mut m, &s, &mut ignore),
            Err(Error::Device(Fault::Temperature))
        );
        assert_eq!(c.state(), State::Failed);
    }
}
#[test]
fn cancelled_command_resumes_exactly_once() {
    let s = world();
    let mut m = cooling();
    let mut d = [Device::EMPTY; 2];
    let mut c = client(&mut d, Service::Cooling);
    s.run(c.start(&mut m, &s)).unwrap();
    m.busy = 1;
    let request = Command::Cool(0, Action::Set(5));
    assert!(
        s.run_within(us(3), c.execute(&mut m, &s, request, &mut ignore))
            .is_none()
    );
    assert_eq!(m.history.len(), 1);
    assert!(
        s.run_within(us(3), c.finish(&mut m, &s, &mut ignore))
            .is_none()
    );
    assert_eq!(m.history.len(), 2);
    assert!(c.begin(&s, request).is_err());
    assert!(s.run(c.finish(&mut m, &s, &mut ignore)).is_ok());
    assert_eq!(m.history.len(), 2);
    assert_eq!(c.devices()[0].cooling.unwrap().vote, Some(5));
}
#[test]
fn cooling_vote_and_another_client() {
    let s = world();
    let mut m = cooling();
    let mut d = [Device::EMPTY; 2];
    let mut c = client(&mut d, Service::Cooling);
    s.run(c.start(&mut m, &s)).unwrap();
    let mut reports = Vec::new();
    m.floor(0, 6);
    for action in [Action::Subscribe(true), Action::Set(4), Action::Get] {
        s.run(c.execute(&mut m, &s, Command::Cool(0, action), &mut |v| {
            reports.push(v);
        }))
        .unwrap();
    }
    let levels = c.devices()[0].cooling.unwrap();
    assert_eq!(levels.requested, Some(4));
    assert_eq!(levels.current, Some(6));
    m.floor(0, 0);
    assert_eq!(
        c.step(&mut m, &s, &mut |v| reports.push(v)),
        Ok(Event::Progress)
    );
    assert_eq!(reports, [Notice::Cooling(0, 4)]);
    assert!(c.stop(&s).is_err());
    s.run(c.release(&mut m, &s, &mut ignore)).unwrap();
    c.stop(&s).unwrap();
    assert!(!m.devices[0].subscribed);
    assert_eq!(m.devices[0].vote, 0);
}
#[test]
fn unsupported_and_rejected_commands() {
    let s = world();
    let mut m = cooling();
    let mut d = [Device::EMPTY; 2];
    let mut c = client(&mut d, Service::Cooling);
    s.run(c.start(&mut m, &s)).unwrap();
    assert_eq!(
        c.begin(&s, Command::Trip(0, TRIPS)),
        Err(Error::Invalid(Invalid::Device))
    );
    assert_eq!(
        c.begin(&s, Command::Cool(1, Action::Set(5))),
        Err(Error::Invalid(Invalid::Level))
    );
    m.inject(Remote::Reject(3));
    let result = s.run(c.execute(&mut m, &s, Command::Cool(0, Action::Set(2)), &mut ignore));
    assert_eq!(
        result,
        Err(Error::Device(Fault::Status(Status::failure(3))))
    );
    assert_eq!(c.state(), State::Online);
    assert_eq!(c.devices()[0].cooling.unwrap().requested, None);
    assert_eq!(m.devices[0].vote, 0);
    m.queue.push_back(level(b"fan", 10));
    assert_eq!(
        c.step(&mut m, &s, &mut ignore),
        Err(Error::Device(Fault::Level))
    );
}
#[test]
fn later_indication_wins_over_query_snapshot() {
    let s = world();
    let mut m = cooling();
    let mut d = [Device::EMPTY; 2];
    let mut c = client(&mut d, Service::Cooling);
    s.run(c.start(&mut m, &s)).unwrap();
    c.begin(&s, Command::Cool(0, Action::Get)).unwrap();
    c.step(&mut m, &s, &mut ignore).unwrap();
    m.queue.push_front(level(b"fan", 7));
    s.run(c.finish(&mut m, &s, &mut ignore)).unwrap();
    assert_eq!(c.devices()[0].cooling.unwrap().current, Some(7));
}
#[test]
fn restore_by_name_and_reject_reduced_maximum() {
    let s = world();
    let mut m = cooling();
    let mut d = [Device::EMPTY; 2];
    let mut c = client(&mut d, Service::Cooling);
    s.run(c.start(&mut m, &s)).unwrap();
    for action in [Action::Set(7), Action::Subscribe(true)] {
        s.run(c.execute(&mut m, &s, Command::Cool(0, action), &mut ignore))
            .unwrap();
    }
    let profile = c.devices()[0].profile().unwrap();
    m.vanish();
    assert_eq!(c.step(&mut m, &s, &mut ignore), Err(Error::Gone));
    c.disconnect(&s);
    let mut m = cooling();
    m.devices.reverse();
    s.run(c.start(&mut m, &s)).unwrap();
    for command in profile.resolve(c.devices()).unwrap().into_iter().flatten() {
        s.run(c.execute(&mut m, &s, command, &mut ignore)).unwrap();
    }
    assert_eq!(m.devices[1].vote, 7);
    assert!(m.devices[1].subscribed);
    assert!(
        Profile::Sensor(c.devices()[1].name, TRIPS)
            .resolve(c.devices())
            .is_err()
    );
    c.disconnect(&s);
    m.devices[1].maximum = Some(6);
    s.run(c.start(&mut m, &s)).unwrap();
    assert_eq!(
        profile.resolve(c.devices()),
        Err(Error::Invalid(Invalid::Level))
    );
}
#[test]
fn storage_and_name_bounds() {
    let mut d = [Device::EMPTY];
    assert!(Controller::new(Service::Sensor, [0; 8], &mut d, CONFIG).is_err());
    for raw in [&[][..], b"x\0", &[b'h'; 33]] {
        assert!(Name::new(raw).is_err());
    }
}
#[test]
fn future_sizes_and_send() {
    let h = NopHal;
    let mut receive = ignore;
    let mut port = Queue::new(1, 4096);
    let mut d = [Device::EMPTY; 2];
    let mut c = client(&mut d, Service::Sensor);
    {
        let f = c.start(&mut port, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.execute(&mut port, &h, Command::Read(0), &mut receive);
        hw::testing::assert_send(&f);
        println!("execute {}", size_of_val(&f));
    }
    {
        let f = c.finish(&mut port, &h, &mut receive);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
    {
        let f = c.release(&mut port, &h, &mut receive);
        hw::testing::assert_send(&f);
        println!("release {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn trip_order(low in -55000..125_000i32,width in 1..30000i32,value in -60000..160_000i32){
        let high=low+width;
        let limits=Limits{low:Some(low),high:Some(high)};
        prop_assert_eq!(limits.trip(value),if value>=high{Some(Trip::High)}else if value<=low{Some(Trip::Low)}else{None});
    }
    #[test]
    fn temperature_roundtrip(low in -55000..125_000i32,width in 1..30000i32){
        let s=world();
        let mut m=sensors();
        let mut d=[Device::EMPTY;2];
        let mut c=client(&mut d,Service::Sensor);
        s.run(c.start(&mut m,&s)).unwrap();
        let limits=Limits{low:Some(low),high:Some(low+width)};
        s.run(c.execute(&mut m,&s,Command::Trip(0,limits),&mut ignore)).unwrap();
        let raw=m.devices[0].low.unwrap();
        m.devices[0].temperature=raw;
        let result=s.run(c.execute(&mut m,&s,Command::Read(0),&mut ignore)).unwrap();
        let Outcome::Temperature(v)=result else{unreachable!()};
        prop_assert_eq!(v.milli_celsius,low);
    }
}

#[test]
fn pending_read_distinguishes_unsent_waiting_and_missing_sample() {
    use ipc::qmi::Interrupted;
    use ipc_model::Boot;
    let s = world();
    for step in 0..=2 {
        let mut service = Boot::new(sensors(), 1);
        let mut d = [Device::EMPTY; 2];
        let mut c = client(&mut d, Service::Sensor);
        s.run(c.start(&mut service, &s)).unwrap();
        s.run(c.execute(&mut service, &s, Command::Trip(0, TRIPS), &mut ignore))
            .unwrap();
        c.begin(&s, Command::Read(0)).unwrap();
        for _ in 0..step {
            assert_eq!(c.step(&mut service, &s, &mut ignore), Ok(Event::Progress));
        }
        assert_eq!(c.awaiting_sample(), (step == 2).then_some(1));
        let accesses = service.port.accesses;
        service.generation = None;
        assert_eq!(c.step(&mut service, &s, &mut ignore), Err(Error::Gone));
        assert_eq!(service.port.accesses, accesses);
        assert_eq!(c.state(), State::Failed);
        c.lost(&s);
        assert_eq!(c.pending(), Some(Command::Read(0)));
        assert_eq!(c.devices()[0].thermal.unwrap().limits, TRIPS);
        assert_eq!(c.devices()[0].thermal.unwrap().reading, None);
        match step {
            0 => assert!(matches!(c.interruption(), Some(Interrupted::Queued(_)))),
            1 => assert!(matches!(c.interruption(), Some(Interrupted::Waiting(_)))),
            _ => {
                assert!(c.interruption().is_none());
                assert_eq!(c.awaiting_sample(), Some(1));
            }
        }
        assert_eq!(c.checked(&service, &s), Err(Error::Invalid(Invalid::State)));
        c.disconnect(&s);
        assert_eq!(c.interruption(), None);
        assert_eq!(c.awaiting_sample(), None);
        assert_eq!(c.pending(), None);
        let mut new = sensors();
        s.run(c.start(&mut new, &s)).unwrap();
        assert!(matches!(
            s.run(c.execute(&mut new, &s, Command::Read(0), &mut ignore)),
            Ok(Outcome::Temperature(Reading {
                sequence: Some(2),
                ..
            }))
        ));
        c.stop(&s).unwrap();
    }
}
#[test]
fn check_cached_levels_and_even_an_empty_release_against_replacement() {
    use ipc_model::Boot;
    let s = world();
    for local in [true, false] {
        let mut original = cooling();
        let mut d = [Device::EMPTY; 2];
        let mut c = client(&mut d, Service::Cooling);
        s.run(c.start(&mut original, &s)).unwrap();
        s.run(c.execute(
            &mut original,
            &s,
            Command::Cool(1, Action::Get),
            &mut ignore,
        ))
        .unwrap();
        assert_eq!(
            c.checked(&original, &s).unwrap()[1]
                .cooling
                .unwrap()
                .current,
            Some(0)
        );
        let mut replacement = Boot::new(cooling(), 0);
        if local {
            assert_eq!(c.checked(&replacement, &s), Err(Error::Gone));
        } else {
            assert_eq!(
                s.run(c.release(&mut replacement, &s, &mut ignore)),
                Err(Error::Gone)
            );
        }
        assert_eq!(replacement.port.accesses, 0);
        assert_eq!(c.state(), State::Failed);
    }
}
#[test]
fn explicit_withdrawal_preserves_the_first_unconfirmed_vote() {
    let s = world();
    let mut m = cooling();
    let mut d = [Device::EMPTY; 2];
    let mut c = client(&mut d, Service::Cooling);
    s.run(c.start(&mut m, &s)).unwrap();
    c.begin(&s, Command::Cool(1, Action::Set(3))).unwrap();
    c.step(&mut m, &s, &mut ignore).unwrap();
    c.lost(&s);
    let interrupted = c.interruption().unwrap();
    assert!(matches!(interrupted, ipc::qmi::Interrupted::Waiting(_)));
    c.lost(&s);
    assert_eq!(c.interruption(), Some(interrupted));
    assert_eq!(c.devices()[1].cooling.unwrap().vote, None);
    assert_eq!(m.devices[1].vote, 3);
    assert_eq!(
        c.step(&mut m, &s, &mut ignore),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(m.queue.len(), 1);
}

#[test]
fn replacement_reports_never_refresh_the_old_inventory() {
    use ipc_model::Boot;
    for service in [Service::Sensor, Service::Cooling] {
        let s = world();
        let mut d = [Device::EMPTY; 2];
        let mut c = client(&mut d, service);
        let (make, old, fresh): (fn() -> Model, _, _) = match service {
            Service::Cooling => (cooling, level(b"pa", 1), level(b"pa", 3)),
            Service::Sensor | Service::SensorV2 => (
                sensors,
                sample(b"bb", Cause::High, Some(SAMPLE), None),
                sample(b"bb", Cause::Low, Some(0xc020_0000), None),
            ),
        };
        let mut p = Boot::new(make(), u64::MAX);
        s.run(c.start(&mut p, &s)).unwrap();
        p.port.queue.push_back(old);
        c.step(&mut p, &s, &mut ignore).unwrap();
        let previous = c.checked(&p, &s).unwrap()[1];
        let mut next = Boot::new(make(), 0);
        next.port.queue.push_back(fresh);
        assert_eq!(c.step(&mut next, &s, &mut |_| panic!()), Err(Error::Gone));
        assert_eq!(next.port.accesses, 0);
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.devices()[1], previous);
        assert!(c.checked(&next, &s).is_err());
        c.disconnect(&s);
        s.run(c.start(&mut next, &s)).unwrap();
        let new = c.checked(&next, &s).unwrap()[1];
        assert_ne!(new, previous);
        assert_eq!(new.thermal.and_then(|t| t.reading), None);
        assert_eq!(new.cooling.and_then(|v| v.current), None);
    }
}
#[test]
fn replacement_cannot_reuse_the_old_mitigation_limit() {
    let s = world();
    let mut p = cooling();
    let mut d = [Device::EMPTY; 2];
    let mut c = client(&mut d, Service::Cooling);
    s.run(c.start(&mut p, &s)).unwrap();
    let mut next = ipc_model::Boot::new(cooling(), 0);
    next.port.devices.reverse();
    let update = Command::Cool(1, Action::Set(7));
    // The old index is limited to four. A fresh list maps it to nine.
    assert_eq!(
        s.run(c.execute(&mut next, &s, update, &mut ignore)),
        Err(Error::Gone)
    );
    assert_eq!(next.port.accesses, 0);
    assert!(c.pending().is_none());
    assert!(c.interruption().is_none());
    c.disconnect(&s);
    s.run(c.start(&mut next, &s)).unwrap();
    s.run(c.execute(&mut next, &s, update, &mut ignore))
        .unwrap();
    assert_eq!(
        c.checked(&next, &s).unwrap()[1].cooling.unwrap().vote,
        Some(7)
    );
}
