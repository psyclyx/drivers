//! SRAM boot and one touch.
use nt36672c::{Controller, Firmware, Report};
use nt36672c_model::{Panel, image, packet};
use spi_model::{SimSpi, TargetBus};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut spi = SimSpi::new(TargetBus::default().with(0, Panel::new(9)));
    let mut c = Controller::new(nt36672c_model::CLIENT);
    let data = image();
    let fw = Firmware::parse(&data).unwrap();
    let info = s.run(c.start(&mut spi, &s, &fw)).unwrap();
    spi.bus
        .target::<Panel>(0)
        .unwrap()
        .queue(packet(&[9, 15, 17, 0x53, 4, 11]));
    let Report::Touch(t) = s.run(c.report(&mut spi, &s)).unwrap() else {
        panic!()
    };
    let p = t.get(0).unwrap();
    assert_eq!(p.x, 245);
    println!("NT36672C {info:?} {p:?}");
}
