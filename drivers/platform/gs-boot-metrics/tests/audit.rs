//! Register ordering and surprise removal on every access boundary.
use gs_boot_metrics::{Config, Controller, Error, regs::METRICS};
use gs_boot_metrics_model::{BYTES, Model};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
fn full() -> Model {
    let mut m = Model::default();
    assert!(m.publish(&[u32::MAX; 30]));
    m
}

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(full(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let c = Controller::new(
            m,
            Config {
                offset: 0,
                bytes: BYTES,
            },
        )?;
        let frame = c.snapshot()?;
        assert_eq!(frame.records().len(), 30);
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
    assert_eq!(audit::fences(&trace, METRICS).count(), 0);
    assert_eq!(audit::sync(&trace, METRICS).count(), 0);
    assert_eq!(plan.accesses(), 64);
    assert!(probe::query::only_reads(&s.trace()));
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
