use exynos_pd::{Domain, Timeouts};
use exynos_pd_model::{Firmware, Model, ModelConfig};
use exynos_pmu::Controller;
use hw::{Bound, time::us};
use sim::{DMA_BASE, Sim, SimMmio};

pub(crate) const fn fast() -> Timeouts {
    Timeouts {
        power: Bound::new(us(10), us(1)),
        lock: Bound::new(us(10), us(1)),
        embedded: us(1),
    }
}
pub(crate) fn world_with(cfg: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(cfg), DMA_BASE)
}
pub(crate) fn world(id: Domain) -> Sim<Model> {
    world_with(ModelConfig {
        on: 1 << id as u8,
        ..ModelConfig::default()
    })
}
pub(crate) fn pmu(h: &Sim<Model>) -> Controller<SimMmio<Model>, Firmware<'_>> {
    Controller::new(
        h.mmio(),
        Firmware(h),
        exynos_pmu::Config {
            cpus: [0; 8],
            enables: [0; 2],
        },
    )
}
