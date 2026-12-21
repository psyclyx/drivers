//! Register ordering and surprise removal on every access boundary.
use arm_ras::{Config, Controller, Error, Kryo, Order, Source};
use arm_ras_model::{Model, ModelConfig};
use arm_sysreg_model::{MAP, Port};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        for cfg in [
            Config::Kryo {
                cpu: Kryo::Gold,
                shared: true,
            },
            Config::Exynos(Order::DsuCore),
        ] {
            let mut c = Controller::new(Port(&m), cfg);
            c.start(&s)?;
            s.with_device(|d, _| d.raise(0, 6, 0, [1, 0]));
            c.resume(&s)?;
            let irq = c.irq_handle()?;
            s.with_device(|d, _| {
                d.raise(0, 0x8400_0006, 0x3800, [0x8000_0001, 0]);
                d.raise(1, 0x2400_0007, 0, [4, 0]);
            });
            let mut results = [None; 2];
            assert_eq!(irq.take_irq(Source::All, &mut results)?, 2);
            assert!(c.rearm()?);
            c.stop(&s)?;
        }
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
    assert_eq!(audit::fences(&trace, MAP).count(), 0);
    assert_eq!(audit::sync(&trace, MAP).count(), 0);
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
