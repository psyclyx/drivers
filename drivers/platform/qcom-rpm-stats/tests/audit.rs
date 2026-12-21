//! Register ordering and surprise removal on every access boundary.
use hw::{BusAddr, Mmio};
use probe::{Faulty, Removal, audit};
use qcom_rpm_stats::{
    Boot, Config, Controller, Error, Layout, MasterConfig, Masters, Timeouts, Version, locate,
};
use qcom_rpm_stats_model::{BOOT_BASE, CLOCK_BASE, MASTER_BASE, Model, SLEEP_BASE, map};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let addr = locate(&m, Layout::Rpm, BusAddr(0))?;
            assert_eq!(addr.0, SLEEP_BASE as u64);
            let c = Controller::new(
                m.window(SLEEP_BASE),
                Config {
                    layout: Layout::Rpm,
                    span: 96,
                },
            )?;
            c.read(1)?;
            let masters = Masters::new(
                m.window(MASTER_BASE),
                MasterConfig {
                    version: Version::V2,
                    count: 5,
                    stride: 4096,
                    span: 20480,
                },
            )?;
            masters.read(3)?;
            let boot = Boot::new(
                m.window(BOOT_BASE),
                m.window(CLOCK_BASE),
                32768,
                Timeouts::LINUX,
            )?;
            boot.markers(true)?;
            boot.ticks(&s).await?;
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
