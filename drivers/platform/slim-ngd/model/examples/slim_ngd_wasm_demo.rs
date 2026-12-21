//! Enumerate a simulated peripheral and reserve a channel.
use sim::{DMA_BASE, Sim};
use slim_ngd::{Config, Controller, Pio, Suspend};
use slim_ngd_model::{Model, Service};
use slimbus::{
    Bus, Client, Disconnect, Elemental, Flow, Format, Logical, Manager, Route, Schedule, Stream,
};
fn main() {
    let mut model = Model::default();
    let cfg = Config::new(model.config().id, model.config().framer);
    let address = Elemental::new(0x1234, 0x77, 3, 2);
    model.bus.attach(address, Logical::new(10).unwrap());
    let s = Sim::new(model, DMA_BASE);
    let mut service = Service::default();
    let mut c = Controller::new(s.mmio(), Pio, cfg).unwrap();
    s.run(c.start(&mut service, &s)).unwrap();
    let la = s.run(c.resolve(&s, address)).unwrap().unwrap();
    s.run(Client(la).write(&mut c, &s, 0x801, 0x80)).unwrap();
    let schedule = Schedule::new(c.framer(), Flow::Source, Format::pcm(48_000, 16)).unwrap();
    let mut stream = Stream::<1>::new(
        la,
        schedule,
        &[Route {
            port: 4,
            channel: 16,
        }],
        Disconnect::Last,
    )
    .unwrap();
    s.run(stream.start(&mut c, &s)).unwrap();
    s.with_device(|m, _| println!("Address {}, {} slots", la.get(), m.bus.used()));
    s.run(stream.stop(&mut c, &s)).unwrap();
    s.run(c.suspend(&mut service, &s, Suspend::Deferred))
        .unwrap();
    s.run(c.resume(&mut service, &s)).unwrap();
    s.run(c.stop(&mut service, &s)).unwrap();
    assert!(!service.active);
}
