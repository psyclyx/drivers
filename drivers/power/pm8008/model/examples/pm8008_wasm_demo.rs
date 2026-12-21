//! Supply and fault handling on a PM8008.
use pm8008::{Config, Controller, Rail};
use pm8008_model::{Fault, ModelConfig, ROUTING, bus, output};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = qcom_i2c_pmic::Controller::new(
        i2c_model::SimI2c::new(bus(ModelConfig::default())),
        ROUTING,
    )
    .unwrap();
    let mut c = Controller::new(Config::linux(0, 1)).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    let rail = Rail::L6;
    let out = s
        .run(c.set_voltage(&mut b, &s, rail, 2_780_000, 2_800_000))
        .unwrap();
    assert_eq!(out.uv, 2_784_000);
    s.run(c.set_enabled(&mut b, &s, rail, true)).unwrap();
    output(&mut b.bus_mut().bus, rail).inject(Fault::OverCurrent);
    assert_eq!(s.run(c.on_irq(&mut b, &s)), Ok(rail.bit()));
    s.run(c.set_enabled(&mut b, &s, rail, false)).unwrap();
    c.stop(&s).unwrap();
    println!(
        "LDO{} set to {} µV and fault serviced",
        rail.number(),
        out.uv
    );
}
