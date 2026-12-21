//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
mod common;
use exynos_dpp::{Channel, Error, Frame, Protection, regs::DMA};
use exynos_dpp_model::{Engine, bind, monitor};

fn run(plan: &Removal) -> (Sim<Engine>, Result<(), Error>) {
    let s = Sim::new(Engine::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = bind(&m, common::config(Channel::Video(1)))?;
            c.adopt(&s)?;
            c.reset(&s).await?;
            c.configure(&s).await?;
            let mut secure = monitor(&s, &m);
            let mut protection = Protection::new(0)?;
            let mut route = false;
            protection.set(&mut c, &mut secure, true, |v| route = v)?;
            assert!(route);
            c.submit(&s, &Frame::linear(&common::rgb()))?;
            s.with_device(|d, _| {
                d.trigger();
                d.complete();
            });
            c.finish(&s).await?;
            c.stop(&s).await?;
            protection.set(&mut c, &mut secure, false, |v| route = v)?;
            assert!(!route);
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
    assert_eq!(audit::fences(&trace, DMA).count(), 0);
    assert_eq!(audit::sync(&trace, DMA).count(), 0);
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
