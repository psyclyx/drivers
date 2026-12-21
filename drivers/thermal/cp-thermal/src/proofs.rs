//! Registration and isolated update invariants.
use crate::{Config, Controller, MAX_SENSORS, Report};
use hw::NopHal;
use thermal::Zones;
#[kani::proof]
fn registration() {
    let cfg = Config {
        sensors: kani::any(),
        registered: kani::any(),
    };
    if cfg.validate().is_ok() {
        assert!(cfg.sensors > 0 && cfg.sensors <= MAX_SENSORS);
        assert_eq!(cfg.registered >> cfg.sensors, 0);
    }
}
#[kani::proof]
fn first_reading() {
    let cfg = Config {
        sensors: MAX_SENSORS,
        registered: kani::any(),
    };
    kani::assume(cfg.registered < 512);
    let mut c = Controller::new(cfg).unwrap();
    c.start(&NopHal).unwrap();
    let sensor: u8 = kani::any();
    kani::assume(sensor < MAX_SENSORS);
    let r = Report {
        sensor,
        trigger: kani::any(),
        milli_celsius: kani::any(),
    };
    let event = c.report(r).unwrap();
    let bound = cfg.registered & (1 << sensor) != 0;
    assert_eq!(event.enable, bound);
    assert_eq!(event.notify, bound && r.trigger);
    assert_eq!(c.cached_temperature(sensor), Some(r.milli_celsius));
    assert!(!c.report(r).unwrap().enable);
    let other: u8 = kani::any();
    if sensor != other {
        assert_eq!(c.cached_temperature(other), None);
    }
    assert_eq!(c.stop(&NopHal), if bound { 1 << sensor } else { 0 });
    assert_eq!(c.cached_temperature(sensor), None);
}
