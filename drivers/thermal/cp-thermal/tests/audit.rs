//! The feed has no register accesses. Disconnect its consumer at
//! each message boundary and verify cache invalidation.
use cp_thermal::{Config, Controller, Report};
use cp_thermal_model::{Fault, Model};
use hw::NopHal;
use thermal::Zones;

#[test]
fn consumer_removal() {
    for k in 0..=18 {
        let cfg = Config::all(9).unwrap();
        let mut c = Controller::new(cfg).unwrap();
        let mut host = Model::new(cfg).unwrap();
        c.start(&NopHal).unwrap();
        for i in 0..18 {
            if i == k {
                host.vanish();
            }
            let r = Report {
                sensor: i % 9,
                trigger: true,
                milli_celsius: i32::from(i) * 500,
            };
            let event = c.report(r).unwrap();
            if i == k {
                assert_eq!(host.apply(&c, event), Err(Fault::Gone));
                break;
            }
            host.apply(&c, event).unwrap();
        }
        assert_eq!(host.notifications.len(), usize::from(k));
        let disabled = c.stop(&NopHal);
        if k == 18 {
            host.disable(&c, disabled).unwrap();
        }
        for i in 0..9 {
            assert_eq!(c.cached_temperature(i), None);
        }
    }
}
