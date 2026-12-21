//! Program a codec value, activate stereo playback and pause.
use sim::{DMA_BASE, FlatRegs, Sim};
use slimbus::{
    Bus, Client, Disconnect, Elemental, Flow, Format, Logical, Manager, Route, Schedule, Stream,
};
use slimbus_model::Model;
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = Model::default();
    let ea = Elemental::new(0x234, 0xa4, 2, 3);
    b.attach(ea, Logical::new(5).unwrap());
    let la = s.run(b.resolve(&s, ea)).unwrap().unwrap();
    s.run(Client(la).write(&mut b, &s, 4, 0x50)).unwrap();
    let schedule = Schedule::new(b.framer(), Flow::Sink, Format::pcm(44_100, 16)).unwrap();
    let routes = [
        Route {
            port: 1,
            channel: 8,
        },
        Route {
            port: 2,
            channel: 9,
        },
    ];
    let mut stream = Stream::<2>::new(la, schedule, &routes, Disconnect::Last).unwrap();
    s.run(stream.start(&mut b, &s)).unwrap();
    s.run(stream.pause(&mut b, &s)).unwrap();
    assert_eq!(b.used(), 120);
    println!(
        "Stereo {:?}, {} slots per superframe",
        schedule.transport(),
        b.used()
    );
    s.run(stream.stop(&mut b, &s)).unwrap();
    assert_eq!(b.used(), 0);
}
