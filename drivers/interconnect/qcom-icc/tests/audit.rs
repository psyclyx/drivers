//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_icc::{Config, Controller, Error, regs::BIMC};
use qcom_icc_model::{Clocks, Model, Service};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let system = Sim::new(Model::default(), DMA_BASE);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut ctrl = Controller::<_, _, 1>::new(&m, system.mmio(), Config::HOLI)?;
            let mut fw = Service::default();
            let mut clocks = Clocks::default();
            ctrl.start(&mut fw, &mut clocks, &s).await?;
            ctrl.stop(&mut fw, &mut clocks, &s).await?;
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
    assert_eq!(audit::fences(&trace, BIMC).count(), 0);
    assert_eq!(audit::sync(&trace, BIMC).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        let expected = if k < plan.accesses() {
            Err(Error::Gone)
        } else {
            Ok(())
        };
        assert_eq!(run(&removal).1, expected, "k={k}");
    }
}
mod system {
    //! Register ordering and surprise removal on every access boundary.
    use probe::{Faulty, Removal, audit};
    use qcom_icc::{Error, qos, regs::SYSTEM};
    use qcom_icc_model::Model;
    use sim::{DMA_BASE, Sim};

    fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
        let s = Sim::new(Model::default(), DMA_BASE);
        let m = Faulty::new(s.mmio(), plan);
        let result = (|| {
            qos::system(&m)?;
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
        assert_eq!(audit::fences(&trace, SYSTEM).count(), 0);
        assert_eq!(audit::sync(&trace, SYSTEM).count(), 0);
        assert!(plan.accesses() > 2);
        println!("{} accesses", plan.accesses());
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            let expected = if k < plan.accesses() {
                Err(Error::Gone)
            } else {
                Ok(())
            };
            assert_eq!(run(&removal).1, expected, "k={k}");
        }
    }
}
