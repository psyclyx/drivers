//! Register ordering and surprise removal on every access boundary.
use hw::Mmio;
use probe::{Faulty, Removal, audit};
use qcom_mpm::{Config, Controller, Error, Pin, Trigger};
use qcom_mpm_model::{IPC_BASE, Model, map};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
            let pin = Pin::new(93)?;
            c.start(&s)?;
            c.configure(&s, pin, Trigger::Both, true).await?;
            c.prepare(&s, None).await?;
            c.enter_sleep(&s)?;
            s.with_device(|d, _| d.input(pin, true));
            let pending = c.irq_handle().take_irq()?;
            c.on_irq(&s, pending)?;
            c.enable(&s, pin, false).await?;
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
    assert_eq!(audit::fences(&trace, map()).count(), 0);
    assert_eq!(audit::sync(&trace, map()).count(), 0);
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
