//! Register ordering and surprise removal on every access boundary.
use exynos_bts::{Config, Controller, Error, Ip, Latency, regs::IP};
use exynos_bts_model::{Model, PROFILE};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut c = Controller::new(m, Config::Ip(&[Some(PROFILE), None, Some(Ip::LINUX)]));
        c.start(&s)?;
        assert_eq!(c.ip()?, PROFILE);
        c.select(
            &s,
            1,
            Latency {
                bus1_mhz: 400,
                ns: 640,
            },
        )?;
        assert_eq!(c.ip()?.urgent.threshold.read, 16);
        c.suspend(&s);
        c.select(&s, 2, Latency::NONE)?;
        c.start(&s)?;
        assert_eq!(c.ip()?, Ip::LINUX);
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
    assert_eq!(audit::fences(&trace, IP).count(), 0);
    assert_eq!(audit::sync(&trace, IP).count(), 0);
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
