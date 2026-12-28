//! Ordering, removal at every access and `Send`.
use hw::{Kind, NopHal, testing::PresetMmio};
use probe::{Faulty, Removal, audit};
use qcom_rpmh_stats::{
    Depth, Error, Residency, Stats, Violators, Watch,
    regs::{DDR_MAGIC, MAGIC},
};
use qcom_rpmh_stats_model::{Mailbox, Model, stats, violators};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::new(), DMA_BASE);
    s.with_device(|d, _| d.log([0x03cc, 0x0501_03e8], &[(8, vec![1; 28])]));
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(hw::time::s(1), async {
            let mut aoss = Mailbox::new(&s);
            let mut counters = stats(&m);
            counters.sleep(Depth::Cxsd)?;
            counters.sync(&s, &mut aoss).await?;
            counters.residency(&mut [Residency::default(); 20])?;
            counters.ddr_votes(&s, &mut aoss).await?;
            counters.cx_votes(&s, &mut aoss).await?;
            let v = violators(&m);
            let log = v.log()?.expect("log");
            assert_eq!(v.blockers(&log)?, 0x0fff_ffff);
            Ok(())
        })
        .expect("stalled");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let full = Removal::after(u64::MAX);
    let (s, r) = run(&full);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, &[]).count(), 0);
    assert_eq!(audit::sync(&trace, &[]).count(), 0);
    s.with_device(|d, _| assert_eq!(d.violations, [""; 0]));
    println!("{} accesses", full.accesses());
    sim::sweep(full.accesses(), |k| {
        let r = run(&Removal::after(k)).1.map_err(|e| e.kind());
        assert_eq!(r, Err(Kind::Gone), "at {k}");
    });
}
#[test]
fn send() {
    let h = NopHal::new();
    let regs = [(DDR_MAGIC.offset, MAGIC)];
    let mut aoss = rpmh_model::Mailbox::default();
    let mut counters = Stats::new(PresetMmio(&regs));
    {
        let f = counters.ddr_votes(&h, &mut aoss);
        hw::testing::assert_send(&f);
        println!("votes {}", size_of_val(&f));
    }
    let mut log = Violators::new(PresetMmio(&regs));
    let f = log.watch(&h, &mut aoss, Watch::Off);
    hw::testing::assert_send(&f);
    println!("watch {}", size_of_val(&f));
}
