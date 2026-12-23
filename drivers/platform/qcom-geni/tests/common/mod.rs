#![allow(dead_code)]
use core::time::Duration;
use hw::Bound;
use qcom_geni::{Config, Controller, Protocol};
use qcom_geni_model::{GeniModel, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};
pub(crate) type World = Sim<GeniModel>;
pub(crate) const UART: Protocol = Protocol::Uart {
    baud: 115_200,
    flow: false,
};
pub(crate) const I2C: Protocol = Protocol::I2c { hz: 400_000 };
pub(crate) const SPI: spi::Client = spi::Client {
    cs: 0,
    max_hz: 12_000_000,
    mode: spi::Mode::Mode0,
};
pub(crate) const EEPROM: i2c::Client = i2c::Client::new(i2c::Addr::new(0x50));
pub(crate) fn fast(protocol: Protocol) -> Config {
    let mut cfg = Config::holi(
        protocol,
        if protocol == UART {
            7_372_800
        } else {
            19_200_000
        },
    );
    let b = Bound::new(Duration::from_millis(1), Duration::from_micros(5));
    cfg.timeouts.cancel = b;
    cfg.timeouts.spi = b;
    cfg.timeouts.i2c = b;
    cfg
}
pub(crate) fn world(protocol: Protocol) -> World {
    let mut model = GeniModel::new(ModelConfig {
        // A UART gets one character per word, so it needs the real depth.
        depth: if protocol == UART { 16 } else { 4 },
        ..ModelConfig::new(protocol.id())
    });
    model.spi = spi_model::TargetBus::default().with(0, spi_model::Loopback);
    model.i2c = i2c_model::TargetBus::new().with(EEPROM.addr, i2c_model::Eeprom::from_fn(|i| i));
    Sim::new(model, DMA_BASE)
}
pub(crate) fn up(protocol: Protocol) -> (World, Controller<SimMmio<GeniModel>>) {
    let s = world(protocol);
    let mut c = Controller::new(s.mmio(), fast(protocol)).unwrap();
    s.run(c.start(&s)).unwrap();
    (s, c)
}
