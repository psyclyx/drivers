//! Register ordering and surprise removal on every access boundary.
use exynos_wdt::{Cluster, Config, Controller, Error};
use exynos_wdt_model::{Model, STRIDE, map};
use hw::Mmio;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let pm = Sim::new(
            exynos_pmu_model::PmuModel::new(exynos_pmu_model::ModelConfig { reset: 2 }),
            DMA_BASE,
        );
        let mut r = exynos_pmu::Controller::new(
            pm.mmio(),
            exynos_pmu_model::Firmware(&pm),
            exynos_pmu_model::CONFIG,
        );
        let mut c = Controller::new(
            m.window(0),
            Some(m.window(STRIDE)),
            Config::zuma(24_000_000),
        )?;
        c.start(&mut r, &s)?;
        c.ping(&s)?;
        s.advance(hw::time::s(13));
        let event = c.irq_handle().take_irq(Cluster::One)?;
        c.on_irq(&s, event)?;
        c.suspend(&s)?;
        c.resume(&mut r, &s)?;
        c.restart(&mut r, &s)?;
        c.stop(&mut r, &s)?;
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
    assert_eq!(audit::fences(&trace, map()).count(), 0);
    assert_eq!(audit::sync(&trace, map()).count(), 0);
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
