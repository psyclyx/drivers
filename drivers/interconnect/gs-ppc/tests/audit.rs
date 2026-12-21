//! Register ordering and surprise removal on every access boundary.
use gs_ppc::{Config, Controller, Error, regs::PPC};
use gs_ppc_model::{Model, STRIDE};
use hw::Mmio;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model<3>>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(
                [m.window(0), m.window(STRIDE), m.window(2 * STRIDE)],
                Config {
                    groups: [2, 1],
                    continuous: false,
                },
            );
            c.start(&s)?;
            s.with_device(|banks, cx| banks.traffic(cx, 1, 100, 20));
            s.advance(hw::time::us(140));
            let sample = c.sample(&s)?;
            assert_eq!(sample.groups[0].index, 1);
            assert_eq!(sample.groups[0].count.ccnt, 140);
            c.suspend(&s)?;
            c.resume(&s)?;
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
    assert_eq!(audit::fences(&trace, PPC).count(), 0);
    assert_eq!(audit::sync(&trace, PPC).count(), 0);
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
