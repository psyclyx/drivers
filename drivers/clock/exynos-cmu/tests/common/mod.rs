use exynos_cmu::{Cmu, Config, Timeouts};
use exynos_cmu_model::{Model, ModelConfig};
use hw::{Bound, Reg, time::us};
use sim::{DMA_BASE, Sim};
pub(crate) const fn fast() -> Timeouts {
    Timeouts {
        update: Bound::new(us(8), us(1)),
    }
}
pub(crate) const CFG: Config = Config {
    timeouts: fast(),
    ..Config::LINUX
};
pub(crate) fn world_with(cfg: ModelConfig) -> Sim<Model> {
    let mut d = Model::new(cfg);
    // Select PLL_SHARED2_D2 on each serial engine's shared 400 MHz
    // root. Firmware also switches on the upstream UART and HSI muxes.
    for off in [0x1098, 0x10ec, 0x10f4] {
        d.set(Cmu::Top, Reg::new(off), 1);
    }
    d.set(Cmu::Hsi0, Reg::new(0x680), 16);
    d.set(Cmu::Peric0, Reg::new(0x620), 16);
    Sim::new(d, DMA_BASE)
}
pub(crate) fn world() -> Sim<Model> {
    world_with(ModelConfig::default())
}
