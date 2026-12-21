//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_ipcc::{Config, Controller, Error, Route, regs::IPCC};
use qcom_ipcc_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            echo: true,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut controller = Controller::new(&m, Config::MPROC)?;
        let route = Route::new(3, 2);
        controller.start(&s)?;
        controller.enable(route, true)?;
        let irq = controller.irq_handle()?;
        controller.doorbell(route)?.notify(&s);
        assert_eq!(irq.take_irq()?, Some(route));
        assert_eq!(irq.take_irq()?, None);
        s.with_device(|m, _| m.reset());
        controller.restore()?;
        controller.stop(&s)?;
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
    assert_eq!(audit::fences(&trace, IPCC).count(), 0);
    assert_eq!(audit::sync(&trace, IPCC).count(), 0);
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
