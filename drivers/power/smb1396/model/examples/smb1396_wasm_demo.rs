//! Dual switcher and current feedback.
use smb1396::{Controller, Measurement, Path, Pump, Request, Sensor};
use smb1396_model::{CONFIG, ModelConfig, ROUTING, bus};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let (devices, probe) = bus(ModelConfig::default());
    let mut b = qcom_i2c_pmic::Controller::new(i2c_model::SimI2c::new(devices), ROUTING).unwrap();
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    let plan = s
        .run(c.apply(
            &mut b,
            &s,
            Request::for_path(Path::Direct(4_000_000), 4_000_000),
        ))
        .unwrap();
    assert!(plan.dual());
    let source = Sensor::Current(Pump::Secondary);
    let current = s
        .run(c.measure(&mut b, &s, source, async {
            assert_eq!(probe.sensor(), Some(source));
            Ok::<i32, hw::Kind>(0)
        }))
        .unwrap();
    assert_eq!(current, Measurement::Microamps(2_850_000));
    s.run(c.stop(&mut b, &s)).unwrap();
    assert!(!probe.contended());
    println!("Limits {plan:?}, feedback {current:?}");
}
