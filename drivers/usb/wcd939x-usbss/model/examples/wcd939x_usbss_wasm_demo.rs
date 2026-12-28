//! USB, a headset and a surge on WASI.
use i2c::Addr;
use i2c_model::SimI2c;
use sim::{DMA_BASE, FlatRegs, Sim};
use wcd939x_usbss::{Cable, Config, Controller, Mode, Orientation};
use wcd939x_usbss_model::{ModelConfig, Switch};
fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let addr = Addr::new(0x0e);
    let mut b = SimI2c::new(Switch::new(ModelConfig::default()).bus(addr));
    let mut c = Controller::new(Config::new(addr)).unwrap();
    h.run(c.start(&mut b, &h)).unwrap();
    h.run(c.request(&mut b, &h, Mode::Usb)).unwrap();
    h.run(c.attach(&mut b, &h, Cable::Usb)).unwrap();
    h.run(c.attach(&mut b, &h, Cable::Aux(Orientation::Cc2)))
        .unwrap();
    b.bus.target_mut::<Switch>(addr).unwrap().surge();
    assert!(h.run(c.check(&mut b, &h)).unwrap());
    let _ = h.run(c.recover(&mut b, &h)).unwrap();
    assert!(!h.run(c.check(&mut b, &h)).unwrap());
    h.run(c.stop(&mut b, &h)).unwrap();
    println!("recovered from a surge in {} transfers", b.transfers);
}
