//! Register ordering and surprise removal on every access boundary.
use coresight::{Component, Error, regs::MANAGEMENT};
use coresight_model::Model;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal, exclusive: bool) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut c = Component::new(m);
        if exclusive {
            c.exclusive()?;
        }
        c.claim(&s)?;
        {
            let guard = c.access(&s)?;
            guard.verify()?;
        }
        c.release(&s)?;
        Ok(())
    })();
    (s, result)
}
#[test]
fn audit_and_removal() {
    for exclusive in [false, true] {
        check(exclusive);
    }
}
fn check(exclusive: bool) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, exclusive);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MANAGEMENT).count(), 0);
    assert_eq!(audit::sync(&trace, MANAGEMENT).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, exclusive).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
