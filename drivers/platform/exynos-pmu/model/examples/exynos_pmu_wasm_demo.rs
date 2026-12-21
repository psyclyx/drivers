//! Exercise a shared camera isolation gate.
use exynos_pmu::{Controller, Gate};
use exynos_pmu_model::{Firmware, PmuModel};
fn main() {
    let sim = sim::Sim::new(PmuModel::default(), sim::DMA_BASE);
    let mut pmu = Controller::new(sim.mmio(), Firmware(&sim), exynos_pmu_model::CONFIG);
    pmu.acquire(Gate::Camera).unwrap();
    pmu.acquire(Gate::Camera).unwrap();
    pmu.release(Gate::Camera).unwrap();
    assert!(pmu.enabled(Gate::Camera).unwrap());
    pmu.release(Gate::Camera).unwrap();
    assert!(!pmu.enabled(Gate::Camera).unwrap());
    println!("Camera isolation restored");
}
