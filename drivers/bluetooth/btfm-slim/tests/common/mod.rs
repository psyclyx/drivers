#![allow(dead_code)]
use btfm_slim::{Addresses, Channels, Config, Controller, Dai, Params, Variant};
use btfm_slim_model::{Model, ModelConfig};
use hw::{
    Bound,
    time::{ms, us},
};
use sim::{DMA_BASE, FlatRegs, Sim};
use slimbus::{Elemental, Logical};

pub(crate) const FM: Params = Params::new(Dai::FmTx, 48_000);
pub(crate) const RX: Params = Params::new(Dai::ScoA2dpRx, 44_100);
pub(crate) const TX: Params = Params::new(Dai::ScoTx, 16_000);
pub(crate) const SPLIT: Params = Params::new(Dai::SplitA2dpRx, 48_000);
pub(crate) const FUNCTIONS: Addresses = Addresses {
    pgd: Elemental::new(0x1214, 0x5701, 3, 4),
    ifd: Elemental::new(0x1214, 0x5701, 2, 4),
};
pub(crate) const CHANNELS: Channels = Channels {
    rx: [177, 178],
    tx: [205, 206, 207],
};
pub(crate) fn pgd() -> Logical {
    Logical::new(7).unwrap()
}
pub(crate) fn ifd() -> Logical {
    Logical::new(8).unwrap()
}
pub(crate) fn config(variant: Variant) -> Config {
    let mut c = Config::new(FUNCTIONS, variant, CHANNELS);
    c.timeouts.present = Bound::new(ms(2), us(100));
    c.timeouts.retry = us(200);
    c.timeouts.reopen = ms(4);
    c
}
pub(crate) type World = Sim<FlatRegs>;
pub(crate) fn new_world() -> World {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
pub(crate) fn model(cfg: Config) -> Model {
    Model::new(ModelConfig::new(cfg, pgd(), ifd()))
}
pub(crate) fn up(variant: Variant) -> (World, Model, Controller) {
    let s = new_world();
    let mut m = model(config(variant));
    let mut c = Controller::new(config(variant)).unwrap();
    s.run(c.start(&mut m, &s)).unwrap();
    (s, m, c)
}
