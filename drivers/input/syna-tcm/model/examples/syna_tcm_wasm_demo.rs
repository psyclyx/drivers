//! TouchComm v2 over SPI and v1 over I²C.
use spi_model::{SimSpi, TargetBus};
use syna_tcm::{Controller, Event, Protocol, Setting, Timeouts, dynamic::Field};
use syna_tcm_model::{
    ModelConfig, Panel,
    legacy::{CLIENT, I2cPanel},
    touch,
};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut spi = SimSpi::new(TargetBus::default().with(0, Panel::new(Protocol::V2)));
    let mut c = Controller::new(syna_tcm_model::CLIENT, 19);
    let mut buf = [0; 2048];
    let info = s.run(c.start(&mut spi, &s, &mut buf)).unwrap();
    assert_eq!(info.max, (1279, 2855));
    spi.bus
        .target::<Panel>(0)
        .unwrap()
        .queue(0x11, &touch(3, 511, 2560));
    let Event::Touch(t, _) = s.run(c.report(&mut spi, &s, &mut buf)).unwrap() else {
        panic!()
    };
    let point = t.frame.get(3).unwrap();
    assert_eq!(point.y, 2560);
    println!("S3908TG {point:?}");
    let id = s
        .run(c.software_reset(&mut spi, &s, &mut buf, Timeouts::RESET))
        .unwrap();
    assert!(id.application());
    s.run(c.run(&mut spi, &s, &mut buf)).unwrap();
    s.run(c.configure(
        &mut spi,
        &s,
        &mut buf,
        Setting::Value(Field::CoordinateFilter, 1),
    ))
    .unwrap();
    assert_eq!(
        s.run(c.parameter(&mut spi, &s, &mut buf, Field::CoordinateFilter))
            .unwrap(),
        1
    );
    let mut panel = I2cPanel::new(ModelConfig::new(Protocol::V1));
    panel.panel.queue(0x11, &touch(1, 123, 456));
    let mut i2c = i2c_model::SimI2c::new(i2c_model::TargetBus::new().with(CLIENT.addr, panel));
    let mut packet = [0; 16];
    let mut sensor = Controller::i2c(CLIENT, &mut packet, 10).unwrap();
    s.run(sensor.start(&mut i2c, &s, &mut buf)).unwrap();
    let Event::Touch(report, None) = s.run(sensor.report(&mut i2c, &s, &mut buf)).unwrap() else {
        panic!("missing report");
    };
    assert_eq!(report.frame.get(1).unwrap().x, 123);
    println!("TouchComm v1 over I2C {:?}", report.frame.get(1).unwrap());
}
