//! Register ordering and surprise removal on every access boundary.
mod common;
use common::{controller, edac, world};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_llcc::{Error, Pmu, pmu::CANOE_CPUS, regs::LLCC};
use qcom_llcc_model::{Injection, LAGG, Model};
use sim::Sim;

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = world();
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut c = controller(&m);
            c.start(&s).await?;
            c.activate(&s, 9).await?;
            c.stale_by_frames(9, 2, false)?;
            c.frame_done(9)?;
            c.deactivate(&s, 9).await?;
            let e = edac(&m);
            e.enable()?;
            s.with_device(|d, _| {
                d.inject(Injection::Ecc {
                    bank: 1,
                    tag: true,
                    double: true,
                    way: 3,
                });
            });
            assert!(e.take_irq()?.is_fatal());
            let mut reads = Pmu::new(m.window(LAGG), CANOE_CPUS);
            reads.enable(4)?;
            reads.disable(4)?;
            Ok(())
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let whole = Removal::after(u64::MAX);
    let (s, r) = run(&whole);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, LLCC).count(), 0);
    assert_eq!(audit::sync(&trace, LLCC).count(), 0);
    println!("{} accesses", whole.accesses());
    for k in 0..=whole.accesses() {
        let cut = Removal::after(k);
        match run(&cut).1 {
            Ok(()) => assert_eq!(cut.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
