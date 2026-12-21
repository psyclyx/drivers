//! Register ordering and surprise removal on every access boundary.
use google_bcl::{Controller, Domain, Error, Profile, Ratios, regs::DIVIDER};
use google_bcl_model::{Model, PROFILE};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let pmu = syscon::Direct::new(hw::testing::ZeroMmio, 0x4000);
        let mut c = Controller::new(m, Domain::Tpu, PROFILE)?;
        c.start(&pmu, &s)?;
        c.status(&pmu, &s)?;
        c.suspend(&s)?;
        c.configure(
            &pmu,
            &s,
            Profile {
                ratios: Ratios::Keep,
                step: u32::MAX,
                output: None,
            },
        )?;
        c.resume(&pmu, &s)?;
        c.configure(&pmu, &s, PROFILE)?;
        c.stop(&pmu, &s)?;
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
    assert_eq!(audit::fences(&trace, DIVIDER).count(), 0);
    assert_eq!(audit::sync(&trace, DIVIDER).count(), 0);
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
