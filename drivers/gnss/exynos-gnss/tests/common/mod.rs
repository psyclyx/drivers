#![allow(dead_code)]
use exynos_gnss::{Config, Controller};
use exynos_gnss_model::{Model, Pin};
use hw::{
    Bound,
    time::{ms, us},
};
use sim::{DMA_BASE, FlatRegs, Sim};
use spi_model::SimSpi;

pub(crate) const SPI: spi::Client = spi::Client {
    cs: 1,
    mode: spi::Mode::Mode0,
    max_hz: 8_000_000,
};
pub(crate) type World = Sim<FlatRegs>;
pub(crate) type Radio = Controller<Pin>;
pub(crate) fn world() -> World {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
pub(crate) fn fast(model: &Model) -> Config<Pin> {
    let mut cfg = Config::new(SPI, model.config().pins());
    cfg.timeouts.ready = Bound::new(ms(2), us(50));
    cfg
}
pub(crate) fn up() -> (World, SimSpi, Model, Radio) {
    let h = world();
    let mut g = Model::default();
    let mut c = Controller::new(fast(&g)).unwrap();
    assert!(!c.start(&mut g, &h).unwrap());
    (h, g.spi(SPI.cs), g, c)
}
