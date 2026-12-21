//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_wdt::{Action, Config, Controller, Error, regs::WDT};
use qcom_wdt_model::Model;
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut c = Controller::new(&m, Config::APSS)?;
        c.start(&s)?;
        c.ping(&s)?;
        s.advance(hw::time::s(11));
        if let Some(irq) = c.irq_handle().take_irq()? {
            c.on_irq(&s, irq, Action::Refresh)?;
        }
        c.suspend(&s)?;
        c.resume(&s)?;
        c.restart(&s)?;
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
    assert_eq!(audit::fences(&trace, WDT).count(), 0);
    assert_eq!(audit::sync(&trace, WDT).count(), 0);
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
