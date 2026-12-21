//! Repeater power handoff and tuning on WASI.
use eusb_repeater::{Config, Controller, Tune, regs};
use eusb_repeater_model::{ModelConfig, Repeater};
use i2c::Addr;
use i2c_model::SimI2c;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let addr = Addr::new(0x31);
    let mut b = SimI2c::new(Repeater::new(ModelConfig::default()).bus(addr));
    let program = [Tune::byte(regs::U_TX_ADJUST_PORT1, 0x5d)];
    let mut c = Controller::new(Config::new(addr, &program)).unwrap();
    h.run(c.supply(&mut b, &h, true, true)).unwrap();
    h.run(c.start(&mut b, &h)).unwrap();
    let status = h.run(c.monitor(&mut b, &h)).unwrap();
    h.run(c.stop(&mut b, &h)).unwrap();
    let p = b.bus.target::<Repeater>(addr).unwrap();
    assert_eq!(p.early(), 0);
    println!(
        "revision {} with {} verified writes",
        status.revision,
        p.writes().len()
    );
}
