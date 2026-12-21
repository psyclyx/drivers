//! Publish one sensor and decode a simulated firmware alert.
use hw::DmaBuffer;
use oplus_sensors::{
    Config, Controller,
    feedback::{self, Event, Reason, Report},
    layout::{self, Device, Hardware, Profile, Sensor, Source},
};
use oplus_sensors_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mut client = Controller::new(Config::LINUX);
    let mut info = sim.alloc(layout::BYTES, 4);
    let events = sim.alloc(feedback::BYTES, 4);
    let light = Device {
        sensor: Sensor::Light,
        source: Source::First,
        hardware: Hardware::registry(1),
    };
    client
        .start(
            &sim,
            &mut info,
            Profile {
                devices: &[light],
                algorithms: &[],
            },
        )
        .unwrap();
    let count = sim.with_device(|d, cx| {
        assert_eq!(
            Model::sensor(cx, info.bus_addr(), light.sensor, light.source),
            light.hardware
        );
        d.feedback(
            cx,
            events.bus_addr(),
            &[Event {
                id: 101,
                count: 3,
                details: [1, 2, 3],
            }],
        )
    });
    let mut out = [Event::default()];
    let first = client.receive(&sim, &events, count, &mut out).unwrap()[0];
    assert!(matches!(first.report(), Report::Device(_, Reason::Bus)));
    println!("{:?} count {}", first.report(), first.count);
    client.stop(&sim);
}
