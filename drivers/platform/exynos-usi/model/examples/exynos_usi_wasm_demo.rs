//! Read 80 EEPROM bytes through the HSI2C interface.
use exynos_usi::Controller;
use exynos_usi_model::{ModelConfig, UsiModel};
use sim::{DMA_BASE, Sim};
fn main() {
    let mut model = UsiModel::new(ModelConfig {
        protocol: exynos_usi_model::I2C_CONFIG.protocol,
    });
    let chip = i2c::Client::new(i2c::Addr::new(0x50));
    model.i2c = i2c_model::TargetBus::new().with(chip.addr, i2c_model::Eeprom::from_fn(|i| i));
    let s = Sim::new(model, DMA_BASE);
    let mut c = Controller::new(s.mmio(), exynos_usi_model::I2C_CONFIG).unwrap();
    s.run(c.start(&s)).unwrap();
    let mut data = [0; 80];
    s.run(chip.write_read(&mut c, &s, &[4], &mut data)).unwrap();
    assert_eq!(data[79], 83);
    println!("USI read {} bytes", data.len());
}
