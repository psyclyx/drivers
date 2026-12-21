#![allow(dead_code)]
use exynos_usi::{Config, Controller, Protocol};
use exynos_usi_model::{ModelConfig, UsiModel};
use hw::{
    Bound,
    time::{ms, us},
};
use sim::{DMA_BASE, Sim, SimMmio};
pub(crate) type World = Sim<UsiModel>;
pub(crate) const UART: Config = Config::zumapro(
    Protocol::Uart {
        baud: 115_200,
        debug: true,
        flow: false,
    },
    24_576_000,
);
pub(crate) const SPI: spi::Client = spi::Client {
    max_hz: 10_000_000,
    cs: 0,
    mode: spi::Mode::Mode0,
};
pub(crate) const EEPROM: i2c::Client = i2c::Client::new(i2c::Addr::new(0x50));

pub(crate) fn fast(mut cfg: Config) -> Config {
    cfg.timeouts.transfer = Bound::new(ms(2), us(10));
    cfg.timeouts.idle = cfg.timeouts.transfer;
    cfg
}
pub(crate) fn world(cfg: Config) -> World {
    let mut dev = UsiModel::new(ModelConfig {
        protocol: cfg.protocol,
    });
    dev.spi = spi_model::TargetBus::default().with(0, spi_model::Loopback);
    dev.i2c = i2c_model::TargetBus::new().with(EEPROM.addr, i2c_model::Eeprom::from_fn(|i| i));
    Sim::new(dev, DMA_BASE)
}
pub(crate) fn up(cfg: Config) -> (World, Controller<SimMmio<UsiModel>>) {
    let s = world(cfg);
    let mut c = Controller::new(s.mmio(), fast(cfg)).unwrap();
    s.run(c.start(&s)).unwrap();
    (s, c)
}
