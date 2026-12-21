//! Register ordering and surprise removal on every access boundary.
use exynos_bcm::{Config, Controller, Counter, Event, Group};
use exynos_bcm_model::Model;
use exynos_bcm_model::{BCM, ModelConfig, firmware};
use exynos_dbgc::Controller as Dbgc;
use exynos_dbgc_model::CONFIG;
use exynos_dbgc_model::Firmware;
use gs_mailbox::regs::MBOX;
use hw::Kind;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Firmware<Model>>, Result<(), Kind>) {
    let s = Sim::new(
        firmware(ModelConfig {
            monitors: 2,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut fw = Dbgc::new(m, CONFIG).map_err(|e| e.kind())?;
            fw.start(&s).await.map_err(|e| e.kind())?;
            let ch = fw.open(&s, BCM).await.map_err(|e| e.kind())?;
            let cfg = Config::perf(2);
            let mut c = Controller::new(s.alloc(cfg.required(), 64), cfg).unwrap();
            {
                let mut port = fw.port(&s, ch).map_err(|e| e.kind())?;
                c.configure(&s, &mut port).await.map_err(|e| e.kind())?;
                let mut g = Group::EMPTY;
                let [rd, cycles] = g.extend([Event::RD_DATA, Event::CYCLES]).unwrap();
                assert_eq!(cycles, Counter::CYCLES);
                c.group(&s, &mut port, 1, &g).await.map_err(|e| e.kind())?;
                c.start(&s, &mut port).await.map_err(|e| e.kind())?;
                s.with_device(|d, _| d.service.add(1, 30, 70, [10; 8]));
                let capture = c.snapshot(&s, &mut port).await.map_err(|e| e.kind())?;
                let row = capture.row(1).unwrap().unwrap();
                assert_eq!((cycles.read(&row), rd.read(&row)), (70, 10));
                c.stop(&s, &mut port).await.map_err(|e| e.kind())?;
            }
            fw.stop(&s).await.map_err(|e| e.kind())?;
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
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}
