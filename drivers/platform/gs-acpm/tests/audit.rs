//! Register ordering and surprise removal on every access boundary.
use cpuidle::exynos::PowerStats;
use gs_acpm::log::{Cursor, Record, Source};
use gs_acpm::power::{Retries, Table};
use gs_acpm::{Error, regs::MBOX};
use gs_acpm_model::{CONFIG, Firmware, bind};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Firmware>, Result<(), Error>) {
    let mut fw = Firmware::default();
    fw.export(b"PMU_STATS", &[0xaa; 8]);
    fw.export(b"FLEXPMU_DBG", &[1; 96]);
    fw.add_log(Source::Preempt, 3, 16);
    fw.log(Source::Preempt, Record([1, 2, 0xfffc, 3]));
    let s = Sim::new(fw, DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = bind(&m, CONFIG)?;
            c.start(&s)?;
            let mut ch = c.channel::<4, _>(3, &s)?;
            let reply = ch.request(&s, [0x1234, u32::MAX, 2, 3]).await?;
            assert_eq!(reply, [0x1234, u32::MAX, 2, 3]);
            c.flush(&s, 3).await?;
            let counts = c.flexpmu()?.unwrap().sample(&s)?;
            assert_eq!(counts.ap_down, 1);
            assert!(
                c.snapshot(&s, Table::Pmu, &mut [0; 16], Retries::LINUX)?
                    .is_some()
            );
            let mut log = [Record::default()];
            let mut pos = Cursor::new(Source::Preempt);
            assert_eq!(c.read_log(&s, &mut pos, &mut log)?, Some(1));
            c.log_text(&s, log[0], &mut [0; 4])?;
            c.ramdump(&s, 0xfff0, &mut [0; 4])?;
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
    assert_eq!(audit::fences(&trace, MBOX).count(), 0);
    assert_eq!(audit::sync(&trace, MBOX).count(), 0);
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
