//! Shared PL330 fixture.
#![allow(dead_code, unreachable_pub)]
use dma::{Cyclic, Direction, Peripheral, Transfer};
use hw::{
    Bound, BusAddr, DmaBuffer, Segment, Window,
    time::{ms, us},
};
use pl330::{Config, Controller, Quirks, Timeouts, Token};
use pl330_model::{ModelConfig, Pl330Model, windows};
use sim::{Sim, SimDma, SimMmio};
pub type S = Sim<Pl330Model>;
pub type D = SimDma<Pl330Model>;
pub type C = Controller<Window<SimMmio<Pl330Model>>, D>;
pub const BASE: BusAddr = BusAddr(0x000b_1234_0000);
pub const FIFO: Peripheral = Peripheral {
    addr: BusAddr(0x0003_0000_1800),
    width: 4,
    burst: 4,
};
pub const LINE: u8 = 31;
pub fn fast() -> Timeouts {
    Timeouts {
        debug: Bound::new(us(30), us(1)),
        stop: Bound::new(us(30), us(1)),
        event: Bound::new(ms(2), us(2)),
    }
}
pub fn config() -> Config {
    Config {
        channels: 3,
        quirks: Quirks::SAMSUNG,
        timeouts: fast(),
        ..Config::new(512)
    }
}
pub fn world_with(cfg: Config, model: ModelConfig) -> (S, C) {
    let s = Sim::new(Pl330Model::new(model), BASE);
    let (m, ext) = windows(s.mmio());
    let c = Controller::new(m, Some(ext), s.alloc(1024, 64), cfg).unwrap();
    (s, c)
}
pub fn world() -> (S, C) {
    world_with(config(), ModelConfig::default())
}
pub fn bring_up(s: &S, c: &mut C) -> Token {
    s.run(c.start(s)).unwrap();
    c.allocate(Some(LINE)).unwrap()
}
pub fn cyclic(s: &S) -> (D, Cyclic, Vec<u8>) {
    let mut data = s.alloc(256, 64);
    let input = (0..=u8::MAX).collect::<Vec<_>>();
    data.write_bytes(0, &input);
    data.sync_for_device(0, 256);
    let ring = Cyclic {
        buffer: Segment::new(data.bus_addr(), 256),
        period: 64,
    };
    (data, ring, input)
}
pub fn transfer(ring: Cyclic) -> Transfer<'static> {
    Transfer::Cyclic {
        direction: Direction::ToDevice,
        peripheral: FIFO,
        ring,
    }
}
pub fn clean(s: &S) {
    s.with_device(|m, _| assert!(m.violations().is_empty(), "{:?}", m.violations()));
}
