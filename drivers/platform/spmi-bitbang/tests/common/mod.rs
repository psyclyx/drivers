#![allow(dead_code)]
use hw::time::us;
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_bitbang::{Config, Controller};
use spmi_bitbang_model::{Model, ModelConfig, Pin};
use spmi_model::Ram;
pub(crate) type World = Sim<FlatRegs>;
pub(crate) fn world() -> World {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
pub(crate) fn page() -> Peripheral {
    Peripheral::new(10, 0x61).unwrap()
}
pub(crate) fn fast(mc: ModelConfig) -> Config<Pin> {
    let mut cfg = mc.adapter();
    cfg.timeouts.half_period = us(1);
    cfg
}
pub(crate) fn up_with(mc: ModelConfig) -> (World, Controller<Pin>, Model) {
    let s = world();
    let mut m = Model::new(mc);
    m.bus.attach(page(), Ram::default());
    let mut c = Controller::new(fast(mc)).unwrap();
    c.start(&mut m, &s).unwrap();
    (s, c, m)
}
pub(crate) fn up() -> (World, Controller<Pin>, Model) {
    up_with(ModelConfig::default())
}
