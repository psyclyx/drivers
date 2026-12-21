//! One removal plan spans physical counting, snapshot status and firmware IPC.
use arm_pmu::{Config as PmuConfig, Controller as Pmu, Id, regs::INST_RETIRED};
use arm_pmu_model::{Level, MAP, Model, ModelConfig, Port};
use exynos_dbgc::{
    Controller, Error,
    ehld::{Config, Monitor, Suspend, snapshot::HEADER},
    plugins::ELD,
};
use exynos_dbgc_model::{
    CONFIG, Firmware,
    snapshot::{Injection, Snapshot},
};
use hw::{Kind, time::ms};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> Result<(), Kind> {
    let s = Sim::new(Firmware::default(), DMA_BASE);
    let pmu = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let header = Sim::new(Snapshot::default(), DMA_BASE);
    let mailbox = Faulty::new(s.mmio(), plan);
    let bank = Faulty::new(pmu.mmio(), plan);
    let words = Faulty::new(header.mmio(), plan);
    let mut p = Pmu::new(Port(&bank), PmuConfig::CORE);
    p.start(&pmu).map_err(|e| e.kind())?;
    let result: Result<(), Error> = s
        .run_within(ms(1000), async {
            let mut c = Controller::new(&mailbox, CONFIG)?;
            c.start(&s).await?;
            let ch = c.open(&s, ELD).await?;
            let config = Config {
                possible: 1,
                interval_ms: 35,
                warnings: 2,
            };
            let mut m = Monitor::<_, Id, 1>::new(&words, ch, config)?;
            m.online(&mut c, &s, 0, &mut p).await?;
            m.start(&mut c, &s).await?;
            let mut tick = m.sampler(0)?;
            pmu.with_device(|d, _| d.emit(INST_RETIRED, 20, Level::User));
            tick.tick(&p)?;
            tick.idle()?;
            tick.wake(5000)?;
            header.with_device(|d, _| d.inject(Injection::Report(0, 1)));
            let irq = m.irq_handle(0)?;
            assert_eq!(irq.take_irq()?.unwrap().raw, 1);
            m.suspend(&mut c, &s, Suspend::Idle, true).await?;
            m.suspend(&mut c, &s, Suspend::Idle, false).await?;
            m.stop(&mut c, &s).await?;
            m.offline(&mut c, &s, 0, &mut p).await?;
            c.close(&s, ch).await?;
            c.stop(&s).await?;
            Ok(())
        })
        .expect("stalled EHLD service");
    result.map_err(|e| e.kind())?;
    p.stop(&pmu).map_err(|e| e.kind())?;
    for (trace, map) in [
        (s.records(), gs_mailbox::regs::MBOX),
        (pmu.records(), MAP),
        (header.records(), HEADER),
    ] {
        assert_eq!(audit::fences(&trace, map).count(), 0);
        assert_eq!(audit::sync(&trace, map).count(), 0);
    }
    assert!(header.with_device(|d, _| d.valid));
    Ok(())
}
#[test]
fn lifecycle() {
    let total = Removal::after(u64::MAX);
    run(&total).unwrap();
    println!("EHLD {} accesses", total.accesses());
    for i in 0..=total.accesses() {
        let plan = Removal::after(i);
        match run(&plan) {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "access {i}"),
            Err(e) => assert_eq!(e, Kind::Gone, "access {i}"),
        }
    }
}
