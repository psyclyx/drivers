//! Synthetic two-target ULD frame read from an initialized SPI target.
use camera_ctrl::vl53l8::{Controller, Fields, Grid, Layout};
use camera_ctrl_model::vl53l8::{Echo, Model, ModelConfig, Report};
use hw::{
    Bound,
    time::{ms, us},
};
use sim::{DMA_BASE, FlatRegs, Sim};
use spi::{Client, Mode};
use spi_model::{SimSpi, TargetBus};

fn main() {
    let client = Client {
        cs: 2,
        mode: Mode::Mode3,
        max_hz: 1_000_000,
    };
    let format = Layout::new(Grid::Four, 2, Fields::SIGMA | Fields::SIGNAL).unwrap();
    let mut reader = Controller::new(client, 32, format).unwrap();
    let mut target = Model::new(ModelConfig::default());
    let mut result = Report::new(format, 42, 0x0137);
    result.temperature = 27;
    result.zones[7].count = 2;
    for (i, distance) in [513, 3156].into_iter().enumerate() {
        result.zones[7].echoes[i] = Echo {
            distance,
            sigma: 256,
            status: 5,
            signal: 17 * 2048,
            ..Echo::default()
        };
    }
    target.publish(result.encode());
    let mut bus = SimSpi::new(TargetBus::default().with(client.cs, target));
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut buf = vec![0; format.bytes()];
    sim.run(reader.start(&mut bus, &sim)).unwrap();
    let frame = sim
        .run(reader.read(&mut bus, &sim, Bound::new(ms(3), us(100)), &mut buf))
        .unwrap();
    assert_eq!(frame.stream_count(), 42);
    assert_eq!(frame.zone(7).unwrap().count, 2);
    assert_eq!(frame.hit(7, 0).unwrap().distance_q2, 513);
    assert_eq!(frame.hit(7, 1).unwrap().distance_q2, 3156);
    assert_eq!(frame.hit(7, 2), None);
    println!(
        "range frame {} zone 7 holds {} targets at {} °C",
        frame.stream_count(),
        frame.zone(7).unwrap().count,
        frame.temperature()
    );
    sim.run(reader.stop(&mut bus, &sim)).unwrap();
    assert_eq!(bus.bus.target::<Model>(client.cs).unwrap().violations(), 0);
}
