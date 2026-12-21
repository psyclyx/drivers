#![allow(dead_code)]

use hw::{
    Bound,
    time::{ms, us},
};
use qcom_ice::{Config, Engine, Timeouts};
use qcom_ice_model::{IceModel, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};

pub(crate) type World = Sim<IceModel>;
pub(crate) type Controller = Engine<SimMmio<IceModel>>;

pub(crate) const fn fast() -> Timeouts {
    Timeouts {
        bist: Bound::new(ms(1), us(20)),
    }
}

pub(crate) fn world_with(cfg: ModelConfig) -> (World, Controller) {
    let sim = Sim::new(IceModel::new(cfg), DMA_BASE);
    let engine = Engine::new(
        sim.mmio(),
        Config {
            timeouts: fast(),
            ..Config::LINUX
        },
    );
    (sim, engine)
}
pub(crate) fn world() -> (World, Controller) {
    world_with(ModelConfig::default())
}
pub(crate) fn bring_up() -> (World, Controller) {
    let (s, mut e) = world();
    s.run(e.start(&s)).unwrap();
    (s, e)
}
