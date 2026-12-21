//! Exercise a complete AoC USB service session on WASI.
use aoc_usb::{Config, Controller, Device, Direction, Ring, wire::MAX_COMMAND};
use aoc_usb_model::{Model, ModelConfig};
use hw::BusAddr;
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let peer = Model::new(ModelConfig {
        latency: 1,
        ..ModelConfig::default()
    });
    let mut bytes = [0; MAX_COMMAND];
    let mut c = Controller::new(peer, &mut bytes, Config::LINUX);
    let device = Device {
        bus: 1,
        number: 2,
        slot: 1,
    };
    let ring = Ring {
        first: BusAddr(0x4000),
        segments: 1,
        per_segment: 256,
        max_packet: 192,
        cycle: true,
        free: 254,
    };
    s.run(c.start(&s, Some(BusAddr(0x1000)))).unwrap();
    s.run(c.notify(&s, device, true)).unwrap();
    s.run(c.ring(&s, Direction::Playback, ring)).unwrap();
    s.run(c.offload(&s, true)).unwrap();
    s.run(c.offload(&s, false)).unwrap();
    s.run(c.notify(&s, device, false)).unwrap();
    s.run(c.stop(&s)).unwrap();
    let (m, _) = c.into_inner();
    assert!(!m.host);
    println!("{} USB service commands acknowledged", m.requests().len());
}
