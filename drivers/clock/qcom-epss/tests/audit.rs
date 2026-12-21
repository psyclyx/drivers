//! Register ordering and surprise removal on every access boundary.
use clock::{Demand, Provider};
use probe::{Faulty, Removal, audit};
use qcom_epss::{Config, Controller, Error, regs::EPSS};
use qcom_epss_model::{INPUTS, Injection, Model};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(&m, Config::holi(INPUTS, 6));
            c.start(&s)?;
            c.request(&mut (), &s, (), Demand::Rate(921_000_000))
                .await?;
            c.cycles(5)?;
            s.with_device(|d, cx| d.inject(cx, Injection::Limit(Some(30))));
            c.on_irq(c.irq_handle().take_irq()?)?;
            s.with_device(|d, cx| d.inject(cx, Injection::Limit(None)));
            c.poll_limit()?;
            c.stop(&s)?;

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
    assert_eq!(audit::fences(&trace, EPSS).count(), 0);
    assert_eq!(audit::sync(&trace, EPSS).count(), 0);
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
mod l3 {
    //! Register ordering and surprise removal on every access boundary.
    use clock::{Demand, Provider};
    use probe::{Faulty, Removal, audit};
    use qcom_epss::{Error, L3, Target, regs::CPUCP};
    use qcom_epss_model::{INPUTS, Model};
    use sim::{DMA_BASE, Sim};

    fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
        let s = Sim::new(Model::default(), DMA_BASE);
        let m = Faulty::new(s.mmio(), plan);
        let result = s
            .run_within(hw::time::ms(1000), async {
                let mut l = L3::new(&m, INPUTS);
                l.start(&s)?;
                for i in 1..=9 {
                    l.request(
                        &mut (),
                        &s,
                        Target::binding(i).unwrap(),
                        Demand::Rate(701_000_000),
                    )
                    .await?;
                }
                l.stop(&s)?;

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
        assert_eq!(audit::fences(&trace, CPUCP).count(), 0);
        assert_eq!(audit::sync(&trace, CPUCP).count(), 0);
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
}
