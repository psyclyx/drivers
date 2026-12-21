//! Fixture for regulator update and fault tests.
use i2c_model::SimI2c;
use pm8008::{Config, Controller, Timeouts};
use pm8008_model::{ModelConfig, ROUTING, bus};
pub(super) type Bridge = qcom_i2c_pmic::Controller<SimI2c, 2>;
pub(super) type World = (sim::Sim<sim::FlatRegs>, Bridge, Controller);
pub(super) const fn fast() -> Timeouts {
    Timeouts {
        startup: hw::time::us(1),
    }
}
pub(super) fn world_with(cfg: ModelConfig) -> World {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let b = Bridge::new(SimI2c::new(bus(cfg)), ROUTING).unwrap();
    let mut c = Config::linux(0, 1);
    c.timeouts = fast();
    (s, b, Controller::new(c).unwrap())
}
pub(super) fn world() -> World {
    world_with(ModelConfig::default())
}
pub(super) fn bring_up() -> World {
    let (s, mut b, mut c) = world();
    s.run(c.start(&mut b, &s)).unwrap();
    (s, b, c)
}
