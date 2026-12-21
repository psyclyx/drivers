//! Register ordering and surprise removal on every access boundary.
use exynos_mct::{Config, Controller, Error, regs::MCT};
use exynos_mct_model::Model;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(&m, Config::v3(24_000_000, 0x400, 2))?;
            c.start(&s).await?;
            let clock = c.counter()?;
            clock.low()?;
            clock.count()?;
            {
                let mut event = c.comparators()?[1].take().unwrap();
                let irq = event.irq_handle();
                event.set_periodic(&s, 1000).await?;
                s.advance(hw::time::ms(1));
                irq.take_irq()?;
                event.set_next_event_ns(&s, 200_000).await?;
                event.shutdown(&s).await?;
            }
            c.suspend(&s).await?;
            c.resume(&s).await?;
            c.stop(&s).await?;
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
    assert_eq!(audit::fences(&trace, MCT).count(), 0);
    assert_eq!(audit::sync(&trace, MCT).count(), 0);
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
