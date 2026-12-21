//! Queue fixtures over synthetic IP-local registers.
#![allow(dead_code, reason = "shared by independent integration test targets")]
use hw::{Bound, Reg, time::us};
use pablo_cmdq::{Config, Controller, Masks, Timeouts, Write, regs as r};
use pablo_cmdq_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub(crate) const LOCAL: Reg<u32> = Reg::new(0x2110);
pub(crate) const FIFO: Reg<u32> = Reg::new(0x2700);
pub(crate) const IMAGE: &[Write<'static>] = &[
    Write::One(LOCAL, 0x1214),
    Write::One(Reg::new(0x210), 0x18),
    Write::Consecutive(Reg::new(0x1300), &[1; 21]),
    Write::Repeat(FIFO, &[21, 22, 23]),
];
pub(crate) fn fast() -> Timeouts {
    Timeouts {
        reset: Bound::new(us(40), us(2)),
        frame: Bound::new(us(750), us(8)),
    }
}
pub(crate) fn cfg() -> Config {
    Config {
        version: ModelConfig::default().version,
        enabled: Masks {
            pipeline: 0x3fff_ffff,
            auxiliary: 7,
            command: 255,
        },
        fatal: Masks {
            pipeline: r::ERRORS,
            auxiliary: 7,
            command: 0xfd,
        },
        groups: 255,
        max_frames: 16,
        addressing: Some(ModelConfig::default().addressing),
        loader_gate: None,
        vertical_blank: false,
        auto_clock: true,
        timeouts: fast(),
    }
}
pub(crate) fn world_with(model: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(model), DMA_BASE)
}
pub(crate) fn world() -> Sim<Model> {
    world_with(ModelConfig::default())
}
pub(crate) fn arena(s: &Sim<Model>, bytes: usize) -> SimDma<Model> {
    let d = s.alloc(bytes, 64);
    s.with_device(|m, _| m.map_loader(&d));
    d
}
pub(crate) fn bring_up(s: &Sim<Model>) -> Controller<SimMmio<Model>> {
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.run(c.start(s)).unwrap();
    c
}
