//! Shared synthetic SoundWire link.
#![allow(dead_code)]
use hw::{
    Bound, Window,
    time::{ms, us},
};
use qcom_swr::{Clock, Config, Controller, Cpu, Timeouts};
use qcom_swr_model::{GATE, Model, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};
use soundwire::{Direction, Endpoint, Horizontal, Id, Number, Path, Port, Protocol, Timing};
use soundwire_model::{Memory, Peripheral};
pub(crate) fn fast() -> Timeouts {
    let b = Bound::new(ms(1), us(20));
    Timeouts {
        clock: b,
        fifo: b,
        broadcast: b,
        enumerate: b,
        prepare: b,
        gate: us(5),
        reset: us(60),
        write_setup: us(1),
        write_hold: us(12),
        read_setup: us(1),
        read_hold: us(12),
        retry: us(12),
        legacy: us(30),
        release: us(40),
    }
}
pub(crate) fn config() -> Config {
    Config {
        timeouts: fast(),
        mode_zero: true,
        ..Config::new(Clock::Mhz9p6, Cpu::Primary)
    }
}
pub(crate) fn number(n: u8) -> Number {
    Number::new(n).unwrap()
}
pub(crate) fn id() -> Id {
    Id::from_raw(0x10c4_5532_1182).unwrap()
}
pub(crate) fn port(p: u8) -> Port {
    Port::new(p).unwrap()
}
pub(crate) fn node(n: u8) -> Peripheral<Memory> {
    let mut d = Peripheral::new(
        number(n),
        Id {
            unique: n - 1,
            ..id()
        },
        Memory::default(),
    );
    d.paging = true;
    d
}
pub(crate) fn model(cfg: ModelConfig) -> Model {
    let mut m = Model::new(cfg);
    m.attach(node(1));
    m
}
pub(crate) type Link = Controller<Window<SimMmio<Model>>, 8>;
pub(crate) fn world_with(cfg: &Config, mc: ModelConfig) -> (Sim<Model>, Link) {
    let s = Sim::new(model(mc), DMA_BASE);
    let c = Controller::new(
        Window::new(s.mmio(), 0),
        Some(Window::new(s.mmio(), GATE)),
        *cfg,
    )
    .unwrap();
    (s, c)
}
pub(crate) fn world() -> (Sim<Model>, Link) {
    world_with(&config(), ModelConfig::default())
}
pub(crate) fn bring_up() -> (Sim<Model>, Link) {
    let (s, mut c) = world();
    s.run(c.start(&s)).unwrap();
    (s, c)
}
pub(crate) fn route(device: u8, channels: u8) -> Path {
    let t = Timing {
        full: true,
        word: Some(24),
        horizontal: Some(Horizontal { start: 3, stop: 12 }),
        offset2: Some(2),
        lane: Some(1),
        group: Some(2),
        packing: Some(true),
        ..Timing::new(400, 7)
    };
    let manager = Endpoint {
        port: port(4),
        channels,
        timing: t,
    };
    Path {
        device: number(device),
        manager,
        peripheral: Endpoint {
            port: port(2),
            ..manager
        },
        direction: Direction::Playback,
        protocol: Protocol::Pcm,
        prepare: true,
    }
}
