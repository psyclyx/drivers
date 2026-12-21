//! ICE download, hardware CRC and P5.x report.
use ili7807s::{Controller, Firmware, Report};
use ili7807s_model::{Panel, image, packet};
use spi_model::{SimSpi, TargetBus};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut spi = SimSpi::new(TargetBus::default().with(1, Panel::default()));
    let mut c = Controller::new(ili7807s_model::CLIENT, (1080, 2400)).unwrap();
    let data = image();
    let fw = Firmware::parse(&data).unwrap();
    let pid = s.run(c.start(&mut spi, &s, &fw)).unwrap();
    spi.bus
        .target::<Panel>(1)
        .unwrap()
        .queue(&packet(1079, 2399));
    let Report::Touch(t) = s.run(c.report(&mut spi, &s)).unwrap() else {
        panic!()
    };
    let point = t.get(0).unwrap();
    assert_eq!(point.y, 2399);
    println!("ILI7807S {pid:#x} {point:?}");
}
