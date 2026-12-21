//! Exchange a VDM through both hidden windows.
use max77759::{Controller, Tx};
use max77759_model::{ADDRESS, CONFIG, Port, ROLES, Target, packet};
use usb_pd::Completion;
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = i2c_model::SimI2c::new(Port::default().bus());
    let mut port = Controller::new(CONFIG);
    let id = s.run(port.start(&mut b, &s)).unwrap();
    s.run(port.configure(&mut b, &s, ROLES, 0x21)).unwrap();
    let sent = s.run(port.send(&mut b, &s, Tx::Message(packet()))).unwrap();
    assert_eq!(sent.tx, Some(Completion::Sent));
    let dev = &mut b.bus.target_mut::<Target>(ADDRESS).unwrap().device;
    assert!(dev.receive(packet()));
    let received = s.run(port.take_irq(&mut b, &s)).unwrap();
    assert_eq!(received.rx, Some(Ok(packet())));
    println!("TCPC product {:#04x} received one VDM", id.product);
}
