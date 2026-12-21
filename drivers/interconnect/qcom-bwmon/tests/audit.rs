//! Register ordering and surprise removal on every access boundary.
use hw::Mmio;
use probe::{Faulty, Removal, audit};
use qcom_bwmon::{Controller, Error, Governor, Tuning, regs::MONITOR};
use qcom_bwmon_model::{CONFIG, LOCAL, Model, ZONES};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(m.window(LOCAL), m.window(0), CONFIG);
            c.start(&s, ZONES)?;
            let irq = c.irq_handle();
            s.with_device(|d, _| d.traffic(0, 5_000_000));
            s.advance(hw::time::ms(4));
            c.on_irq(&s, irq.take_irq()?.unwrap())?;
            c.configure(&s, ZONES)?;
            c.throttle(&s, 3)?;
            c.poll(&s)?;
            c.suspend(&s)?;
            c.resume(&s)?;
            c.stop(&s)?;
            let mut g = Governor::new(
                Tuning {
                    sample_ms: 4,
                    ..Tuning::LINUX
                },
                800,
            )?;
            c.start(&s, g.zones(CONFIG)?)?;
            let mut path = interconnect_model::Sink::default();
            s.with_device(|d, _| d.traffic(0, 8 << 20));
            s.advance(hw::time::ms(4));
            let latched = irq.take_irq()?.unwrap();
            let decision = c.regulate(&s, &mut g, Some(&latched))?;
            assert_eq!(decision.measured, 2000);
            g.flush(&mut path, &mut (), &s).await?;
            c.stop(&s)?;
            g.release(&mut path, &mut (), &s).await?;
            Ok(())
        })
        .unwrap();
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MONITOR).count(), 0);
    assert_eq!(audit::sync(&trace, MONITOR).count(), 0);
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
