//! Service a companion timer while observing the primary reset deadline.
use exynos_wdt::{Cluster, Config, Controller};
use exynos_wdt_model::{Model, STRIDE};
use hw::Mmio;
use sim::{DMA_BASE, Sim};
fn main() {
    let pm = Sim::new(
        exynos_pmu_model::PmuModel::new(exynos_pmu_model::ModelConfig { reset: 2 }),
        DMA_BASE,
    );
    let mut r = exynos_pmu::Controller::new(
        pm.mmio(),
        exynos_pmu_model::Firmware(&pm),
        exynos_pmu_model::CONFIG,
    );
    let h = Sim::new(Model::default(), DMA_BASE);
    let m = h.mmio();
    let cfg = Config::zuma(24_000_000);
    let mut c = Controller::new(m.window(0), Some(m.window(STRIDE)), cfg).unwrap();
    c.start(&mut r, &h).unwrap();
    h.advance(hw::time::s(13));
    assert!(h.irq_asserted());
    let irq = c.irq_handle().take_irq(Cluster::One).unwrap();
    c.on_irq(&h, irq).unwrap();
    let left = c
        .snapshot(Cluster::Zero)
        .unwrap()
        .time_left(cfg.hz)
        .unwrap();
    println!(
        "Cluster {:?} warning, {:?} left before reset",
        irq.cluster, left
    );
    c.ping(&h).unwrap();
    c.stop(&mut r, &h).unwrap();
}
