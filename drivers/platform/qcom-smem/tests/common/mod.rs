//! SMEM fixtures and short wait bounds.
#![allow(dead_code)]
use hw::{Bound, time::ms};
use qcom_smem::{Config, Controller, Timeouts};
use qcom_smem_model::{Model, ModelConfig, firmware};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
pub(crate) const LEN: usize = 16384;
pub(crate) const fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            mutex: Bound::new(ms(8), ms(1)),
        },
        ..Config::APPS
    }
}
pub(crate) type Smem = Controller<SimMmio<Model>, SimDma<Model>>;
pub(crate) fn world_with(cfg: ModelConfig) -> (Sim<Model>, Smem) {
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let c = Controller::new(s.mmio(), s.alloc(LEN, 4096), fast()).unwrap();
    (s, c)
}
pub(crate) fn world() -> (Sim<Model>, Smem) {
    world_with(ModelConfig::default())
}
pub(crate) fn map<T>(s: &Sim<Model>, f: impl FnOnce(&mut [u8]) -> T) -> T {
    s.with_bus(|bus| f(bus.region_mut(DMA_BASE)))
}
pub(crate) fn partitions(s: &Sim<Model>) -> Vec<usize> {
    map(s, |b| firmware::partitioned(b, &[2, 5], 650))
}
