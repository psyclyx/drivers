//! Read fuel gauge values after programming a synthetic model.
use i2c_model::SimI2c;
use max77779::{Controller, Gauge, Sense, Timeouts, calibration::Retries};
use max77779_model::{FG, ModelConfig, NV, PMIC, pack};
fn main() {
    let mut b = SimI2c::new(
        ModelConfig {
            por: true,
            ..ModelConfig::default()
        }
        .bus(),
    );
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let id = s.run(Controller::new(PMIC).start(&mut b, &s)).unwrap();
    let mut g = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    s.run(g.load(&mut b, &s, NV, id.firmware, &pack(), Retries::LINUX))
        .unwrap();
    let v = s.run(g.sample(&mut b, &s)).unwrap();
    assert_eq!(v.voltage, 4_000_000);
    println!("Gauge {} µV {} µA", v.voltage, v.current);
}
