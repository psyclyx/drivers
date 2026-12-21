//! Shared synthetic DMA setup.
#![allow(dead_code, reason = "shared by independent integration test targets")]
use blit::{Address, Engine};
use exynos_lme::{Config, Controller, Job, Timeouts, Vector};
use exynos_lme_model::{Model, ModelConfig, Power};
use hw::{Bound, time::us};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
pub(crate) type Host = Controller<SimMmio<Model>, SimDma<Model>, 6>;

pub(crate) fn fast() -> Timeouts {
    Timeouts {
        reset: Bound::new(us(40), us(2)),
        idle: Bound::new(us(40), us(2)),
        frame: Bound::new(us(240), us(8)),
    }
}
pub(crate) fn cfg() -> Config {
    Config {
        timeouts: fast(),
        ..Config::LINUX
    }
}
pub(crate) fn world_with(config: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(config), DMA_BASE)
}
pub(crate) fn world() -> Sim<Model> {
    world_with(ModelConfig {
        radius: 0,
        ..ModelConfig::default()
    })
}
pub(crate) fn buffers(s: &Sim<Model>) -> [SimDma<Model>; 6] {
    let b = core::array::from_fn(|_| s.alloc(4096, 64));
    s.with_device(|m, _| m.map(&b).unwrap());
    b
}
pub(crate) fn host(s: &Sim<Model>, config: Config) -> Host {
    Controller::new(s.mmio(), config, buffers(s)).unwrap()
}
pub(crate) fn bring_up(s: &Sim<Model>) -> (Host, Power) {
    let mut c = host(s, cfg());
    let mut power = Power::default();
    s.run(c.start(s, &mut power)).unwrap();
    (c, power)
}
pub(crate) fn basic() -> Job {
    Job::new(16, 16)
}
pub(crate) fn read<const N: usize>(c: &mut Host, index: u8, offset: u32) -> [u8; N] {
    let mut bytes = [0; N];
    c.buffers()
        .read(Address::new(index, offset), &mut bytes)
        .unwrap();
    bytes
}
pub(crate) fn vector(c: &mut Host, offset: u32) -> Vector {
    Vector::from_bytes(read(c, 2, offset))
}
