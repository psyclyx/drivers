//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_gdsc::{Config, Controller, Error, regs::GDSC};
use qcom_gdsc_model::Model;
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut domain = Controller::new(
                &m,
                Config {
                    trigger: true,
                    retain: true,
                    clock_wait: Some(8),
                    ..Config::DIRECT
                },
            )?;
            domain.start(&s).await?;
            domain.acquire(&s).await?;
            domain.hardware(&s, true).await?;
            domain.hardware(&s, false).await?;
            domain.release(&s).await?;
            domain.stop(&s).await?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GDSC).count(), 0);
    assert_eq!(audit::sync(&trace, GDSC).count(), 0);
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
