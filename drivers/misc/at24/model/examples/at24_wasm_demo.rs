//! Program and verify a range spanning two banks.
use at24::{Chip, Config, Controller};
use at24_model::{ModelConfig, install};
use i2c::Addr;
use i2c_model::SimI2c;
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let mut bus = SimI2c::default();
    let base = Addr::new(0x50);
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    install(&mut bus.bus, ModelConfig::new(base, Chip::C08, 16)).unwrap();
    let mut cfg = Config::new(base, Chip::C08);
    cfg.page_size = 16;
    let mut c = Controller::new(cfg).unwrap();
    s.run(async {
        c.start(&mut bus, &s).await.unwrap();
        c.write(&mut bus, &s, 252, b"two banks").await.unwrap();
        let mut data = [0; 9];
        c.read(&mut bus, &s, 252, &mut data).await.unwrap();
        assert_eq!(&data, b"two banks");
        c.stop(&mut bus, &s).await.unwrap();
    });
    println!("at24 programmed and verified {} bytes", c.completed());
}
