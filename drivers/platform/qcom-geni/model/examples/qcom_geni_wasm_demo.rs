//! GENI SE in SPI mode.
use qcom_geni::{Config, Controller, Protocol};
use qcom_geni_model::{GeniModel, ModelConfig};
use sim::{DMA_BASE, Sim};
use spi::{Client, Mode, Spi, Transfer};
fn main() {
    let mut hw = GeniModel::new(ModelConfig::new(1));
    hw.spi = spi_model::TargetBus::default().with(0, spi_model::Loopback);
    let s = Sim::new(hw, DMA_BASE);
    let mut port = Controller::new(s.mmio(), Config::holi(Protocol::Spi, 24_000_000)).unwrap();
    s.run(port.start(&s)).unwrap();
    let client = Client {
        cs: 0,
        max_hz: 12_000_000,
        mode: Mode::Mode0,
    };
    let mut data = [0; 4];
    s.run(port.transfer(&s, client, &mut [Transfer::Duplex(b"holi", &mut data)]))
        .unwrap();
    assert_eq!(&data, b"holi");
    println!("GENI SPI loopback {data:?}");
}
