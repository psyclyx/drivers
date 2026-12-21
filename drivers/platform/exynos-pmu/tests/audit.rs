//! Register ordering and surprise removal on every access boundary.
use cpuidle::exynos::{Route as WakeRoute, Wake};
use exynos_pmu::{Controller, Error, Gate, WakeMask, regs};
use exynos_pmu_model::{Firmware, PmuModel};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use watchdog::{Route, Router};

fn run(plan: &Removal) -> (Sim<PmuModel>, Result<(), Error>) {
    let s = Sim::new(PmuModel::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut ctrl = Controller::new(m, Firmware(&s), exynos_pmu_model::CONFIG);
        ctrl.cpu_on(7)?;
        ctrl.record_boot(regs::SYSIP_DAT0, exynos_pmu::restart::BootMode::Update)?;
        ctrl.reset_cause(1)?;
        ctrl.set_route(
            0,
            Route {
                count: true,
                reset: true,
            },
        )?;
        ctrl.set_route(0, Route::default())?;
        ctrl.acquire(Gate::Nfc)?;
        ctrl.enabled(Gate::Nfc)?;
        ctrl.acquire(Gate::Ufs)?;
        ctrl.arm(WakeMask::MASKED, WakeRoute::Sicd([0xf00, 0]))?;
        ctrl.wake_reason()?;
        ctrl.prepare(WakeMask::MASKED)?;
        ctrl.wake_status()?;
        ctrl.wake_mask()?;
        ctrl.release(Gate::Ufs)?;
        ctrl.release(Gate::Nfc)?;
        ctrl.enabled(Gate::Nfc)?;
        Ok(())
    })();
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, regs::PMU).count(), 0);
    assert_eq!(audit::sync(&trace, regs::PMU).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
