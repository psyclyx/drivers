//! Register ordering and surprise removal on every access boundary.
use coresight_tgu::{Controller, Error, Limits, Program, Status, regs::MAP};
use coresight_tgu_model::Model;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut p = Program::new(Limits {
            steps: 3,
            conditions: 4,
            registers: 8,
            comparisons: 8,
            lines: 4,
        })?;
        p.group(2, 3, 7, u32::MAX)?;
        p.condition(2, 3, 1, 0x1234)?;
        p.compare(7, 17, 18)?;
        let mut c = Controller::new(&m, &p);
        c.start(&s)?;
        let irq = c.irq_handle(3)?;
        s.with_device(|d, _| {
            d.trigger(
                Status {
                    trigger: u32::MAX,
                    timer: 0,
                    counter: u32::MAX,
                },
                8,
            )
        });
        c.on_irq(irq.take_irq()?)?;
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
    assert_eq!(audit::fences(&trace, &MAP).count(), 0);
    assert_eq!(audit::sync(&trace, &MAP).count(), 0);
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
