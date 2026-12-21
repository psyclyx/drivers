//! Report parsing, lifetime and cached readings.
use cp_thermal::{Config, Controller, Invalid, MAX_SENSORS, Report, State, Update};
use cp_thermal_model::{Fault, Model};
use hw::{NopHal, testing::assert_send};
use proptest::prelude::*;
use thermal::Zones;

fn sample(sensor: u8, trigger: bool, milli_celsius: i32) -> Report {
    Report {
        sensor,
        trigger,
        milli_celsius,
    }
}
#[test]
fn invalid_configurations() {
    for n in [0, 10, u8::MAX] {
        assert_eq!(Config::all(n), Err(Invalid::Count(n).into()));
    }
    for n in 1..=MAX_SENSORS {
        let cfg = Config::all(n).unwrap();
        assert_eq!(cfg.registered.count_ones(), u32::from(n));
        assert_eq!(
            Config {
                sensors: n,
                registered: 1 << n
            }
            .validate(),
            Err(Invalid::Registration(1 << n).into())
        );
    }
}
#[test]
fn parse_records() {
    for (line, r) in [
        ("  +1 0 -35520\n", sample(1, false, -35_520)),
        ("8\t-1\t2147483647", sample(8, true, i32::MAX)),
        ("0    92  -2147483648", sample(0, true, i32::MIN)),
    ] {
        assert_eq!(Report::parse(line), Ok(r));
    }
    for line in [
        "",
        "0 0",
        "1 2 3 4",
        "1 2 x",
        "-1 2 3",
        "1 2147483648 3",
        "1 0 -2147483649",
        "256 1 4",
        "0 0 0\0",
    ] {
        assert_eq!(Report::parse(line), Err(Invalid::Record.into()));
    }
}
#[test]
fn first_sample_update_and_rearm() {
    let cfg = Config::all(3).unwrap();
    let mut zones = Controller::new(cfg).unwrap();
    assert_send(&zones);
    let mut host = Model::new(cfg).unwrap();
    let r = sample(2, true, 15_500);
    assert_eq!(zones.report(r), Err(Invalid::State.into()));
    zones.start(&NopHal).unwrap();
    assert_eq!(zones.start(&NopHal), Err(Invalid::State.into()));
    assert_eq!(zones.cached_temperature(2), None);
    for first in [true, false] {
        let event = zones.report(r).unwrap();
        assert_eq!(
            event,
            Update {
                report: r,
                enable: first,
                notify: true
            }
        );
        host.apply(&zones, event).unwrap();
    }
    assert_eq!(zones.cached_temperature(2), Some(15_500));
    assert_eq!(host.notifications, [r, r]);
    assert!(zones.invalidate(2).unwrap());
    host.disable(&zones, 4).unwrap();
    assert!(!zones.invalidate(2).unwrap());
    assert_eq!(zones.cached_temperature(2), None);
    let event = zones.report(sample(2, false, -1200)).unwrap();
    host.apply(&zones, event).unwrap();
    assert_eq!(zones.cached_temperature(2), Some(-1200));
    assert_eq!(host.notifications, [r, r]);
    let disable = zones.stop(&NopHal);
    assert_eq!(zones.state(), State::Stopped);
    assert_eq!(disable, 4);
    host.disable(&zones, disable).unwrap();
    assert_eq!(zones.stop(&NopHal), 0);
    zones.start(&NopHal).unwrap();
    assert_eq!(zones.cached_temperature(2), None);
}
#[test]
fn unregistered_sensor_and_invalid_id() {
    let mut c = Controller::new(Config {
        sensors: 4,
        registered: 1,
    })
    .unwrap();
    c.start(&NopHal).unwrap();
    let r = sample(3, true, 0);
    assert_eq!(
        c.report(r),
        Ok(Update {
            report: r,
            enable: false,
            notify: false
        })
    );
    assert_eq!(c.temperature(3), Ok(Some(0)));
    assert_eq!(c.enabled(), 0);
    for id in [4, 9, 31, 255] {
        assert_eq!(
            c.report(sample(id, true, -100)),
            Err(Invalid::Sensor(id).into())
        );
        assert_eq!(c.temperature(id), Err(Invalid::Sensor(id).into()));
        assert_eq!(c.invalidate(id), Err(Invalid::Sensor(id).into()));
        assert_eq!(c.cached_temperature(id), None);
    }
    assert_eq!(c.cached_temperature(3), Some(0));
}
#[test]
fn host_detects_stale_and_duplicate_enables() {
    let cfg = Config::all(3).unwrap();
    let mut c = Controller::new(cfg).unwrap();
    let mut host = Model::new(cfg).unwrap();
    c.start(&NopHal).unwrap();
    let first = c.report(sample(0, false, 8)).unwrap();
    host.apply(&c, first).unwrap();
    assert_eq!(host.apply(&c, first), Err(Fault::Order));
    let next = c.report(sample(0, true, 9)).unwrap();
    assert_eq!(host.apply(&c, first), Err(Fault::Order));
    assert_eq!(host.disable(&c, 1), Err(Fault::Order));
    host.apply(&c, next).unwrap();
    assert_eq!(host.notifications, [next.report]);
}
proptest! {
    #[test]
    fn numeric_fields(sensor:u8, trigger:i32, value:i32){
        let line=format!("{sensor} {trigger} {value}");
        prop_assert_eq!(Report::parse(&line),Ok(sample(sensor,trigger!=0,value)));
    }
    #[test]
    fn independent_samples(registered in 0u16..512, values in prop::collection::vec((0u8..9,any::<i32>(),any::<bool>()),0..80)){
        let cfg=Config{sensors:9,registered};
        let mut c=Controller::new(cfg).unwrap();
        let mut host=Model::new(cfg).unwrap();
        c.start(&NopHal).unwrap();
        let mut cache=[None;9];
        for (sensor,value,trigger) in values{
            let e=c.report(sample(sensor,trigger,value)).unwrap();
            host.apply(&c,e).unwrap();
            cache[usize::from(sensor)]=Some(value);
            prop_assert_eq!(host.enabled(),c.enabled());
            for id in 0..9{prop_assert_eq!(c.cached_temperature(id),cache[usize::from(id)]);}
        }
        let disabled=c.stop(&NopHal);
        host.disable(&c,disabled).unwrap();
        prop_assert_eq!(host.enabled(),0);
    }
}
