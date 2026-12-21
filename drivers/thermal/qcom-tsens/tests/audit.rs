//! Register ordering and surprise removal on every access boundary.
use hw::Mmio;
use probe::{Faulty, Removal, audit};
use qcom_tsens::{Config, Controller, Error, Recovery, Trips, recover, regs::TM};
use qcom_tsens_model::{Injection, Model, ROOT, Reset};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(
                m.window(ROOT),
                m.window(0),
                Config {
                    zero: true,
                    ..Config::V26
                },
            );
            c.start(&s)?;
            c.set_trips(
                &s,
                15,
                Trips {
                    low: Some(-5000),
                    high: Some(80_000),
                },
            )?;
            c.zero()?;
            let irq = c.irq_handle()?;
            s.with_device(|d, _| {
                d.temperature(15, 120_000);
                d.inject(Injection::Bark(2));
            });
            c.on_irq(irq.take_irq()?)?;
            c.critical(15)?;
            c.arm_critical(15)?;
            let mut bus = Reset {
                bus: scm_model::Model::default(),
                group: &[&s],
            };
            recover(
                core::slice::from_mut(&mut c),
                0,
                &mut bus,
                &s,
                Recovery::LINUX,
            )
            .await?;
            c.sample(&s, 15).await?;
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
    assert_eq!(audit::fences(&trace, TM).count(), 0);
    assert_eq!(audit::sync(&trace, TM).count(), 0);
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
