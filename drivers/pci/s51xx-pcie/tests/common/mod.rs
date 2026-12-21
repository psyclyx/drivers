#![allow(dead_code)]
use s51xx_pcie::Controller;
use s51xx_pcie_model::{Fault, Function, Model, ModelConfig};
use sim::{Sim, SimMmio};

pub(crate) type World = Sim<Model>;
pub(crate) type Link = Controller<SimMmio<Model>>;
pub(crate) fn world_with(cfg: ModelConfig) -> (World, Link, Function) {
    let s = Sim::new(Model::new(cfg), sim::DMA_BASE);
    let d = Controller::new(s.mmio(), cfg.driver()).unwrap();
    (s.clone(), d, Function(s))
}
pub(crate) fn world() -> (World, Link, Function) {
    world_with(ModelConfig::default())
}
pub(crate) fn active() -> (World, Link, Function) {
    let (s, mut d, c) = world();
    s.run(d.start(&s, &c)).unwrap();
    (s, d, c)
}
pub(crate) fn inject(s: &World, f: Fault) {
    s.with_device(|m, _| m.inject(f));
}
pub(crate) fn check(s: &World, numbers: &[u16]) {
    s.with_device(|m, _| {
        assert_eq!(m.delivered(), numbers);
        assert_eq!(m.violations(), 0);
    });
}
