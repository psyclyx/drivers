//! Start the codec, play to pulse code headphones and stop.
use sim::{DMA_BASE, FlatRegs, Sim};
use soundwire::{Direction, Endpoint, Frame, Id, Number, Path, Port, Protocol, Schedule, Timing};
use soundwire_model::{Memory, Model as Link, ModelConfig as LinkConfig, Peripheral};
use wcd939x::{
    Clock, Config, Controller, Headphone, Headphones, Links, Mode, Playback, Routes, Signals,
    Stream, regs as r,
};
use wcd939x_model::{Model, ModelConfig};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let id = Id::from_raw(0x320d_2340_1802).unwrap();
    let links = Links {
        tx: Number::new(2).unwrap(),
        rx: Number::new(4).unwrap(),
    };
    let mut tx = Link::new(LinkConfig::default());
    tx.attach(Model::new(ModelConfig::default()).peripheral(links.tx, id));
    let mut rx = Link::new(LinkConfig::default());
    rx.attach(Peripheral::new(links.rx, id, Memory::default()));
    let mut codec = Controller::new(Config::new([2700; 4])).unwrap();
    s.run(codec.start(&mut tx, &s, links)).unwrap();
    println!("{:?}", codec.detected().unwrap());

    let side = Some(Headphone {
        gain: 4,
        compander: true,
    });
    let path = Playback::Headphones(Headphones {
        left: side,
        right: side,
        mode: Mode::AbHiFi,
        stream: Stream::Pcm(Clock::Mhz9p6),
        crosstalk: None,
    });
    let end = Endpoint {
        port: Port::new(6).unwrap(),
        channels: 3,
        timing: Timing::new(64, 1),
    };
    let paths = [Path {
        device: links.rx,
        manager: end,
        peripheral: end,
        direction: Direction::Playback,
        protocol: Protocol::Pcm,
        prepare: true,
    }];
    let frame = Frame::new(48, 16).unwrap();
    let bindings = [Signals::PCM_L, Signals::PCM_R].map(|s| s.binding().unwrap());
    let routes = Routes {
        schedule: Schedule::new(9_600_000, frame, &paths).unwrap(),
        bindings: &bindings,
    };
    s.run(codec.play(&mut tx, &mut rx, &s, path, routes))
        .unwrap();
    let die = |tx: &Link<Model>| tx.devices[&links.tx].target.value(r::HPH);
    assert_eq!(die(&tx) & 0xf0, 0xf0);
    println!("Headphones on after {:?}", s.now());
    let empty = Schedule::new(9_600_000, frame, &[]).unwrap();
    s.run(codec.stop_playback(&mut tx, &mut rx, &s, empty))
        .unwrap();
    s.run(codec.stop(&mut tx, &s)).unwrap();
    assert_eq!(die(&tx) & 0xf0, 0);
}
