//! Receive a VDM and transmit a cable reset on the modeled bus.
use qcom_pdphy::{Controller, Filter, Tx};
use qcom_pdphy_model::{CONFIG, PAGE, Phy, SINK, bus, packet};
use usb_pd::{Completion, Reset};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = bus();
    let mut c = Controller::new(CONFIG);
    s.run(c.start(&mut b, &s, SINK, Filter::PORT)).unwrap();
    assert!(b.target::<Phy>(PAGE).unwrap().receive(packet()));
    assert_eq!(s.run(c.receive(&mut b, &s)).unwrap(), Some(packet()));
    s.run(c.submit(&mut b, &s, Tx::Signal(Reset::Cable)))
        .unwrap();
    let irq = b.target::<Phy>(PAGE).unwrap().take_irq();
    let report = s.run(c.on_irq(&mut b, &s, irq)).unwrap();
    assert_eq!(report.completion, Some(Completion::Sent));
    println!("VDM and cable reset delivered");
}
