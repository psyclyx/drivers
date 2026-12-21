//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_qdss::{Controller, Error, Features, regs::AO_MAP};
use qcom_qdss_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            features: Features::ALWAYS_ON,
            epoch: u64::MAX,
            hz: 0,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut c = Controller::new(m, Features::ALWAYS_ON)?;
        c.start(&s)?;
        assert_eq!(c.timestamp(&s)?, u64::MAX);
        assert_eq!(c.timestamp(&s)?, u64::MAX);
        c.stop(&s)?;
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
    assert_eq!(audit::fences(&trace, &AO_MAP).count(), 0);
    assert_eq!(audit::sync(&trace, &AO_MAP).count(), 0);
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
