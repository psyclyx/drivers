//! Service test fixtures.
#![allow(dead_code, unreachable_pub)]
use aoc_usb::{Config, Controller, Device, Ring, Timeouts};
use aoc_usb_model::{Model, ModelConfig};
use hw::{Bound, BusAddr, time::us};
use sim::{DMA_BASE, FlatRegs, Sim};

pub type S = Sim<FlatRegs>;
pub const DEVICE: Device = Device {
    bus: 2,
    number: 78,
    slot: 255,
};
pub const RING: Ring = Ring {
    first: BusAddr(0xf000),
    segments: 2,
    per_segment: 256,
    max_packet: 192,
    cycle: true,
    free: 509,
};
pub fn fast() -> Timeouts {
    let limit = Bound::new(us(10), us(2));
    Timeouts {
        drain: limit,
        send: limit,
        reply: limit,
    }
}
pub fn config() -> Config {
    Config {
        counter: 254,
        timeouts: fast(),
    }
}
pub fn world_with(cfg: ModelConfig) -> (S, Model) {
    (Sim::new(FlatRegs::new(0), DMA_BASE), Model::new(cfg))
}
pub fn world() -> (S, Model) {
    world_with(ModelConfig::default())
}
pub fn bring_up<P: ipc::Packet>(s: &S, c: &mut Controller<'_, P>) {
    s.run(c.start(s, Some(BusAddr(1 << 40)))).unwrap();
}
