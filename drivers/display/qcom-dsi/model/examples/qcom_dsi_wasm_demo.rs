//! DCS readback over the pattern generator FIFO.
use dsi_model::{CLIENT, LINK};
use qcom_dsi::{Config, Controller};
use qcom_dsi_model::Host;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::new(LINK, 12, 8)).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    s.run(CLIENT.brightness(&mut c, &s, 0x456)).unwrap();
    c.stream(&s, true).unwrap();
    c.mode_set(&s, LINK.with_vfp_refresh(30).unwrap()).unwrap();
    s.with_device(|host, _| host.vblank());
    assert!(c.take_irq().unwrap().unwrap().video);
    let mut bytes = [0; 2];
    let n = s.run(CLIENT.read(&mut c, &s, 0x52, &mut bytes)).unwrap();
    assert_eq!((n, u16::from_be_bytes(bytes)), (2, 0x456));
    c.stream(&s, false).unwrap();
    s.run(c.stop(&s)).unwrap();
    println!("qcom-dsi read brightness {}", u16::from_be_bytes(bytes));
}
