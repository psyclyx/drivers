//! Access a PMIC page over a modeled ACPM queue.
use gs_acpm_model::{CONFIG, Firmware, bind};
use i2c::{Addr, Client, I2c};
use i2c_acpm::{Config, Controller};
use i2c_acpm_model::Speedy;
use i2c_model::{Eeprom, TargetBus};
use sim::{DMA_BASE, Sim};
fn main() {
    let a = Addr::new(0);
    let bank = TargetBus::new().with(a, Eeprom::from_fn(|i| i));
    let mut fw = Firmware::new(Speedy::default().with(0, bank));
    fw.add(3, gs_acpm::Kind::Queue, 8, 4, true);
    let s = Sim::new(fw, DMA_BASE);
    let mut ipc = bind(s.mmio(), CONFIG).unwrap();
    ipc.start(&s).unwrap();
    let mut bus =
        Controller::new(ipc.channel::<4, _>(3, &s).unwrap(), Config { channel: 0 }).unwrap();
    s.run(bus.write_masked8(&s, a, 0x12, 0x0f, 0xff)).unwrap();
    let reg = s.run(Client::new(a).read_reg8(&mut bus, &s, 0x12)).unwrap();
    assert_eq!(reg, 0x1f);
    println!("Speedy masked register {reg:#x}");
}
