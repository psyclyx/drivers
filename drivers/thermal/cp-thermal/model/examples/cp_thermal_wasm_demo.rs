//! Publish two measurements, issue one update, then disconnect.
use cp_thermal::{Config, Controller, Report};
use cp_thermal_model::Model;
use hw::NopHal;
use thermal::Zones;
fn main() {
    let cfg = Config::all(3).unwrap();
    let mut c = Controller::new(cfg).unwrap();
    let mut host = Model::new(cfg).unwrap();
    c.start(&NopHal).unwrap();
    for line in ["1 0 15000", "1 1 28500"] {
        let event = c.report(Report::parse(line).unwrap()).unwrap();
        host.apply(&c, event).unwrap();
    }
    println!(
        "Sensor 1 {:?} m°C, {} triggers",
        c.cached_temperature(1),
        host.notifications.len()
    );
    let disabled = c.stop(&NopHal);
    host.disable(&c, disabled).unwrap();
}
